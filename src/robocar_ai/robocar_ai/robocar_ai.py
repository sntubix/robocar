#!/usr/bin/python3

# Copyright (c) 2024 University of Luxembourg, MIT License

import time
import threading
from collections import deque
import torch
from torchvision.utils import save_image
import numpy as np
import cv2
import matplotlib.pyplot as plt
import math

import physical_ai_av
from alpamayo1_5.models.alpamayo1_5 import Alpamayo1_5
from alpamayo1_5.load_physical_aiavdataset import load_physical_aiavdataset
from alpamayo1_5 import helper
from alpamayo1_5.viz_utils import make_camera_grid

import rclpy
from rclpy.node import Node
from tf_transformations import quaternion_from_euler
from sensor_msgs.msg import CompressedImage
from robocar_msgs.msg import Localization, Planning, Path


class RoboCarAI(Node):
    PERIOD = 0.1 # 10Hz
    MAX_PERIOD = 0.5
    CAM_HISTORY_LEN = 4
    CAM_W = 1920
    CAM_H = 1080

    def __init__(self):
        super().__init__('robocar_ai')

        self.__prev_res_stamp = 0

        # localization history
        self.__mtx_loc = threading.Lock()
        self.__loc_h_stamp = self.get_clock().now()
        self.__loc_h = deque(maxlen=16)

        # cameras history
        self.__nb_cameras = 4 #TODO arg ?
        self.__mtx_cam = [threading.Lock() for _ in range(self.__nb_cameras)]
        self.__cam_h_stamp = [self.get_clock().now() for _ in range(self.__nb_cameras)]
        self.__frame_h = [deque(maxlen=RoboCarAI.CAM_HISTORY_LEN) for _ in range(self.__nb_cameras)]
        self.__cam_h   = [deque(maxlen=RoboCarAI.CAM_HISTORY_LEN) for _ in range(self.__nb_cameras)]

        # load model
        self.__model = Alpamayo1_5.from_pretrained("nvidia/Alpamayo-1.5-10B",
                                                   cache_dir="/workspaces/robocar/cache", # TODO change this with arg
                                                   local_files_only=True, #TODO change this with arg
                                                   dtype=torch.bfloat16).to("cuda")
        self.__processor = helper.get_processor(self.__model.tokenizer)

        # publisher
        self.__pub_trajectory = self.create_publisher(Planning, "planning/trajectory", 1)

        # subscribers
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.__sub_loc = self.create_subscription(Localization, "localization/localization",
                                                  self.on_loc, qos_profile)
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE
        )
        self._cg_cam_front = rclpy.callback_groups.MutuallyExclusiveCallbackGroup()
        self._cg_cam_front_t = rclpy.callback_groups.MutuallyExclusiveCallbackGroup()
        self._cg_cam_left = rclpy.callback_groups.MutuallyExclusiveCallbackGroup()
        self._cg_cam_right = rclpy.callback_groups.MutuallyExclusiveCallbackGroup()
        self.__sub_cam_front = self.create_subscription(CompressedImage,
                                                     "sensors/cam_front/compressed",
                                                     self.on_cam_front, qos_profile,
                                                     self._cg_cam_front)
        self.__sub_cam_front_t = self.create_subscription(CompressedImage,
                                                     "sensors/cam_front_t/compressed",
                                                     self.on_cam_front_t, qos_profile,
                                                     self._cg_cam_front_t)
        self.__sub_cam_left = self.create_subscription(CompressedImage,
                                                     "sensors/cam_left/compressed",
                                                     self.on_cam_left, qos_profile,
                                                     self._cg_cam_left)
        self.__sub_cam_right = self.create_subscription(CompressedImage,
                                                     "sensors/cam_right/compressed",
                                                     self.on_cam_right, qos_profile,
                                                     self._cg_cam_right)

        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.__sub_route = self.create_subscription(Path, "map/route",
                                                    self.on_route, qos_profile)

        # start inference thread
        self.__run_thread = threading.Thread(target=self._run)
        self.__run_thread.start()

    def __to_vehicle_frame(self, loc_h: list[Localization]) -> tuple[torch.tensor]:
        ref_x = loc_h[-1].x
        ref_y = loc_h[-1].y
        ref_z = 0.0 # don't use z for now
        ref_yaw = loc_h[-1].yaw
        ref_pitch = 0.0 # don't use pitch for now
        ref_roll = 0.0 # don't use roll for now

        cy, sy = np.cos(ref_yaw), np.sin(ref_yaw)
        cp, sp = np.cos(ref_pitch), np.sin(ref_pitch)
        cr, sr = np.cos(ref_roll), np.sin(ref_roll)

        ref_rot_t = np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp, cp*sr, cp*cr]
        ], dtype=float).T

        v_xyz = []
        v_rot = []
        for loc in loc_h:
            map_x = loc.x
            map_y = loc.y
            map_z = 0.0 # don't use z for now
            map_yaw = loc.yaw
            map_pitch = 0.0 # don't use pitch for now
            map_roll = 0.0 # don't use roll for now

            cy, sy = np.cos(map_yaw), np.sin(map_yaw)
            cp, sp = np.cos(map_pitch), np.sin(map_pitch)
            cr, sr = np.cos(map_roll), np.sin(map_roll)

            map_rot = np.array([
                [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                [-sp, cp*sr, cp*cr]
            ], dtype=float)

            v_xyz.append(torch.from_numpy(ref_rot_t @ np.array([map_x - ref_x,
                                                                map_y - ref_y,
                                                                map_z - ref_z])))
            v_rot.append(torch.from_numpy(ref_rot_t @ map_rot))

        v_xyz = torch.stack(v_xyz).unsqueeze(0).unsqueeze(0)
        v_rot = torch.stack(v_rot).unsqueeze(0).unsqueeze(0)

        return v_xyz, v_rot

    def __save_result(self, pred_xy: np.ndarray, stamp: int, curr_frame: cv2.typing.MatLike, cot: str):
        import matplotlib.pyplot as plt

        x = -pred_xy[:, 1]
        y = pred_xy[:, 0]

        # create plot
        fig = plt.figure(figsize=(6, 6))
        plt.plot(x, y, marker="o", color="blue")
        plt.axis("equal")
        plt.tight_layout()
        fig.canvas.draw()

        # extract the ARGB string
        argb = np.frombuffer(fig.canvas.tostring_argb(), dtype=np.uint8)
        w, h = fig.canvas.get_width_height()
        argb = argb.reshape((h, w, 4))
        plt.close()

        # ARGB -> RGBA -> RGB
        rgba = argb[:, :, [1, 2, 3, 0]]   # shift bytes
        traj_img = rgba[:, :, :3]         # drop alpha

        # resize to match camera image height
        traj_img = cv2.resize(traj_img, (curr_frame.shape[1], curr_frame.shape[0]))

        # add chain of thought text
        curr_frame = cv2.putText(curr_frame, cot, (40, 40),
                                 cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 2)

        # concatenate horizontally and convert to BGR
        result = np.hstack((curr_frame, traj_img))
        result = cv2.cvtColor(result, cv2.COLOR_RGB2BGR)

        cv2.imwrite(f"results/{stamp}.png", result)

    def __to_trajectory(self, pred_xy: np.ndarray) -> Planning:
        # TODO trajectory in vehicle frame ?
        DT = 0.1

        planning = Planning()
        planning.header.stamp = self.get_clock().now() # TODO loc stamp
        planning.header.frame_id = "vehicle"
        planning.state = 0 #STATE_STANDBY # TODO change to drive
        planning.target_velocity = 20 # TODO target_velocity
        planning.obstacle_type = 0 #OBJ_NONE
        planning.obstacle_d = -1.0
        planning.obstacle_dv = 0.0

        #self.get_logger().info(f"{pred_xy.shape}")
        if pred_xy.shape != (64, 2):
            return planning

        x = pred_xy[:,0]
        y = pred_xy[:,1]

        # TODO check computed values
        dt = RoboCarAI.PERIOD
        vx = np.gradient(x, dt)
        vy = np.gradient(y, dt)
        yaw = np.arctan2(vy, vx)
        vel = np.sqrt(vx**2 + vy**2)
        accel = np.gradient(vel, dt)

        for i in range(len(x)):
            waypoint = TrajectoryPoint()
            waypoint.header = planning.header

            # position
            waypoint.pose.position.x = float(x[i])
            waypoint.pose.position.y = float(y[i])
            waypoint.pose.position.z = 0.0

            # orientation
            q = quaternion_from_euler(0.0, 0.0, float(yaw[i]))
            waypoint.pose.orientation.x = q[0]
            waypoint.pose.orientation.y = q[1]
            waypoint.pose.orientation.z = q[2]
            waypoint.pose.orientation.w = q[3]

            # velocity
            waypoint.velocity.linear.x = math.cos(yaw[i]) * float(vel[i])
            waypoint.velocity.linear.y = math.sin(yaw[i]) * float(vel[i])
            waypoint.velocity.linear.z = 0.0

            # acceleration
            waypoint.acceleration.linear.x = math.cos(yaw[i]) * float(accel[i])
            waypoint.acceleration.linear.y = math.sin(yaw[i]) * float(accel[i])
            waypoint.acceleration.linear.z = 0.0

            planning.trajectory.points.append(waypoint)

        return planning

    def _run(self):
        while True:
            start = time.time()
            now = self.get_clock().now()
            skip = False

            # print("**********************************")
            # clip_id = "8916a9f6-667f-4727-a645-ec3f84d4ea4e"
            # avdi = physical_ai_av.PhysicalAIAVDatasetInterface()

            # camera_configs = {
            #     "1 cam (front wide)": [
            #         avdi.features.CAMERA.CAMERA_FRONT_WIDE_120FOV,  #1
            #     ],
            #     "2 cam (front wide + front tele)": [
            #         avdi.features.CAMERA.CAMERA_FRONT_WIDE_120FOV,  #1
            #         avdi.features.CAMERA.CAMERA_FRONT_TELE_30FOV,   #6
            #     ],
            #     "4 cam (left + front wide + right + front tele)": [
            #         avdi.features.CAMERA.CAMERA_CROSS_LEFT_120FOV,  #0
            #         avdi.features.CAMERA.CAMERA_FRONT_WIDE_120FOV,  #1
            #         avdi.features.CAMERA.CAMERA_CROSS_RIGHT_120FOV, #2
            #         avdi.features.CAMERA.CAMERA_FRONT_TELE_30FOV,   #6
            #     ],
            # }

            # all_data = {}
            # all_model_inputs = {}

            # for config_name, cam_features in camera_configs.items():
            #     data = load_physical_aiavdataset(
            #         clip_id,
            #         avdi=avdi,
            #         camera_features=cam_features,
            #     )

            #     all_data[config_name] = data
            #     all_model_inputs[config_name] = model_inputs

            # results = {}
            # for config_name, model_inputs in all_model_inputs.items():
            #     print(f"Running inference: {config_name}")

                #TODO save image
                # camera_grid = make_camera_grid(
                #     data["image_frames"], camera_indices=data["camera_indices"]
                # )
                # images = data["image_frames"].flatten(0, 1)

            # compare the cot outputs
            #for config_name, res in results.items():
                # print(f"Chain-of-Thought — {config_name}")
                # print(res["cot"] + "\n")

            # print("**********************************")

            with self.__mtx_loc:
                # check if history data is too old
                if (now - self.__loc_h_stamp).nanoseconds * 1e-9 > RoboCarAI.MAX_PERIOD:
                    #self.__loc_h.clear() #TODO remove comment, add eval mode
                    pass

                if len(self.__loc_h) > 0:
                    ego_history = self.__to_vehicle_frame(list(self.__loc_h))

                    if (ego_history[0].shape != torch.Size([1, 1, 16, 3])):
                        skip = True

                    if (ego_history[1].shape != torch.Size([1, 1, 16, 3, 3])):
                        skip = True

                else:
                    skip = True

            cam_history = None
            for i in range(self.__nb_cameras):
                with self.__mtx_cam[i]:
                    # check if history data is too old
                    if (now - self.__cam_h_stamp[i]).nanoseconds * 1e-9 > RoboCarAI.MAX_PERIOD:
                        self.__cam_h[i].clear()
                        #pass

                    if len(self.__cam_h[i]) > 0:
                        # TODO pop ? what history direction to use ? oldest to newest ? same for ego_history?
                        _cam_history = torch.cat(list(self.__cam_h[i]), dim=1)

                        # TODO check input format: RGB, etc and img size
                        if _cam_history.shape != torch.Size([1, 4, 3, RoboCarAI.CAM_H, RoboCarAI.CAM_W]):
                            skip = True
                            break

                        if i == 0:
                            cam_history = _cam_history
                        else:
                            cam_history = torch.cat((cam_history, _cam_history), dim=0)

                    else:
                        skip = True
                        break

            if (cam_history is None) or (cam_history.shape != torch.Size([self.__nb_cameras, 4, 3, RoboCarAI.CAM_H, RoboCarAI.CAM_W])):
                skip = True

            if skip:
                time.sleep(max(RoboCarAI.PERIOD - (time.time() - start), 0.0))
                continue

            messages = helper.create_message(
                frames=cam_history.flatten(0, 1), #data["image_frames"].flatten(0, 1)
                camera_indices=torch.tensor([1]), #TODO match between cam index and cam type # camera_indices=data["camera_indices"]
                num_frames_per_camera=4, #TODO use arg
                nav_text="continue straight if possible" #TODO change
                # use_nav_prompt: bool = False,
            )

            inputs = self.__processor.apply_chat_template(
                messages,
                tokenize=True,
                add_generation_prompt=False,
                continue_final_message=True,
                return_dict=True,
                return_tensors="pt",
            )

            model_inputs = {
                "tokenized_data": inputs,
                "ego_history_xyz": ego_history[0], #data["ego_history_xyz"],
                "ego_history_rot": ego_history[1], #data["ego_history_rot"],
            }
            model_inputs = helper.to_device(model_inputs, "cuda")

            # torch.cuda.manual_seed_all(42)
            with torch.autocast("cuda", dtype=torch.bfloat16):
                pred_xyz, pred_rot, extra = self.__model.sample_trajectories_from_data_with_vlm_rollout(
                    data=model_inputs,
                    top_p=0.98,
                    temperature=0.6,
                    num_traj_samples=4, # was 16
                    max_generation_length=256,
                    return_extra=True,
                )

            # the size is [batch_size, num_traj_sets, num_traj_samples]
            # print("Chain-of-Causation (per trajectory):\n", extra["cot"][0])

            # gt_xy = data["ego_future_xyz"].cpu()[0, 0, :, :2].T.numpy()
            # pred_xy = pred_xyz.cpu().numpy()[0, 0, :, :, :2].transpose(0, 2, 1)
            # diff = np.linalg.norm(pred_xy - gt_xy[None, ...], axis=1).mean(-1)
            # min_ade = diff.min()
            # print("minADE:", min_ade, "meters")
            # print(
            #     "Note: VLA-reasoning models produce nondeterministic outputs due to trajectory sampling, "
            #     "hardware differences, etc. With num_traj_samples=1 (set for GPU memory compatibility), "
            #     "variance in minADE is expected. For visual sanity checks, see notebooks/inference.ipynb"
            # )

            pred_xy = pred_xyz.cpu().numpy()[0, 0, 0, :, :2]
            self.__pub_trajectory.publish(self.__to_trajectory(pred_xy))

            # save result
            stamp = int(start * 1000)
            if (stamp - self.__prev_res_stamp) >= 5000:
                self.__prev_res_stamp = stamp

                with self.__mtx_cam:
                    curr_frame = self.__frame_h[0][-1].copy() #TODO match between cam index and cam type

                self.__save_result(pred_xy, stamp, curr_frame, str(extra["cot"][0]))

            sleep_time = max(RoboCarAI.PERIOD - (time.time() - start), 0.0)
            #self.get_logger().info(f"{sleep_time}")
            time.sleep(sleep_time)

    def on_loc(self, loc: Localization):
        loc_stamp = rclpy.time.Time.from_msg(loc.header.stamp)

        with self.__mtx_loc:
            if (len(self.__loc_h) == 0) or (loc_stamp - self.__loc_h_stamp).nanoseconds * 1e-9 >= RoboCarAI.PERIOD:
                self.__loc_h.append(loc)
                self.__loc_h_stamp = loc_stamp

    def on_camera(self, frame: CompressedImage, index: int):
        img = np.frombuffer(frame.data, np.uint8)
        if img.size == 0:
            return

        img = cv2.imdecode(img, cv2.IMREAD_COLOR)
        if img is None:
            return

        # convert to tensor
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        img_tensor = torch.from_numpy(img).float()
        img_tensor = img_tensor.permute(2, 0, 1)
        img_tensor = img_tensor.unsqueeze(0).unsqueeze(0)

        frame_stamp = rclpy.time.Time.from_msg(frame.header.stamp)

        with self.__mtx_cam[index]:
            if (len(self.__cam_h[index]) == 0) or (frame_stamp - self.__cam_h_stamp[index]).nanoseconds * 1e-9 >= RoboCarAI.PERIOD:
                self.__frame_h[index].append(img)
                self.__cam_h[index].append(img_tensor)
                self.__cam_h_stamp[index] = frame_stamp

    def on_cam_front(self, frame: CompressedImage):
        self.on_camera(frame, 0)

    def on_cam_front_t(self, frame: CompressedImage):
        self.on_camera(frame, 1)

    def on_cam_left(self, frame: CompressedImage):
        self.on_camera(frame, 2)

    def on_cam_right(self, frame: CompressedImage):
        self.on_camera(frame, 3)

    def on_route(self, route: Path):
        pass


def main(args=None):
    rclpy.init(args=args)
    robocar_ai = RoboCarAI()
    rclpy.spin(robocar_ai)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
