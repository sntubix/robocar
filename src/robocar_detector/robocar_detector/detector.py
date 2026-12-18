#!/usr/bin/python3

# Copyright (c) 2024 University of Luxembourg, MIT License

import numpy as np
from ultralytics import YOLO
import cv2

import rclpy
import ament_index_python.packages
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from robocar_msgs.msg import Object2d, Objects2d


class Detector(Node):
    def __init__(self, use_ov=False):
        super().__init__('robocar_detector')
        self.__use_ov = use_ov
        self.__conf_tfl = 0.25
        self.__conf_objects = 0.35
        # self.__nms_iou_tfl = 0.7
        # self.__nms_iou_objects = 0.7

        models_path = f"{ament_index_python.packages.get_package_share_directory("robocar_detector")}/models"
        if (self.__use_ov):
            self.__model_tfl = YOLO(f"{models_path}/tfl_m_openvino_model/", task="detect")
            self.__model_objects = YOLO(f"{models_path}/yolo11s_openvino_model/", task="detect")
        else:
            self.__model_tfl = YOLO(f"{models_path}/tfl_m.pt", task="detect")
            self.__model_objects = YOLO(f"{models_path}/yolo11s.pt", task="detect")

        # publisher
        self._pub_objects = self.create_publisher(Objects2d, "perception/camera/objects2d", 1)

        # subscriber
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE
        )
        self._sub_camera = self.create_subscription(CompressedImage,
                                                    "sensors/cam_front/compressed",
                                                    self.on_camera, qos_profile)

    def match_label(self, label: str) -> int:
        match label:
            # traffic lights
            case "green":
                return 4
            case "yellow":
                return 5
            case "red":
                return 6
            # objects
            case "car":
                return 7
            case "person":
                return 8
            case "bicycle":
                return 7
            case "motorcycle":
                return 7
            case "bus":
                return 7
            case "truck":
                return 7
            case "train":
                return 7
        return -1

    def on_camera(self, frame: CompressedImage):
        img = np.frombuffer(frame.data, np.uint8)
        if img.size == 0:
            return
        img = cv2.imdecode(img, cv2.IMREAD_COLOR)
        if img is None:
            return

        objects = []

        # traffic light detector
        if (self.__use_ov):
            results = self.__model_tfl.predict(img, verbose=False, conf=self.__conf_tfl,
                                               device="intel:gpu")
        else:
            results = self.__model_tfl.predict(img, verbose=False, conf=self.__conf_tfl)
        for result in results:
            for i in range(result.boxes.xyxy.size(0)):
                cls_int = self.match_label(self.__model_tfl.names[int(result.boxes.cls[i].item())])
                if cls_int < 0:
                    continue

                objects.append(Object2d(header=frame.header,
                                        type=cls_int,
                                        conf=result.boxes.conf[i].item(),
                                        x1=result.boxes.xyxy[i][0].item(),
                                        y1=result.boxes.xyxy[i][1].item(),
                                        x2=result.boxes.xyxy[i][2].item(),
                                        y2=result.boxes.xyxy[i][3].item()))

        # object detection
        if (self.__use_ov):
            results = self.__model_objects.predict(img, verbose=False, conf=self.__conf_objects,
                                                   device="intel:gpu")
        else:
            results = self.__model_objects.predict(img, verbose=False, conf=self.__conf_objects)
        for result in results:
            for box in result.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                cls_int = self.match_label(self.__model_objects.names[int(box.cls[0].item())])
                if cls_int < 0:
                    continue

                objects.append(Object2d(header=frame.header,
                                        type=cls_int,
                                        conf=box.conf[0].item(),
                                        x1=float(x1),
                                        y1=float(y1),
                                        x2=float(x2),
                                        y2=float(y2)))

        # img = cv2.resize(img, (1600, 900))
        # cv2.imshow('frame', img)
        # if cv2.waitKey(1) == ord('q'):
        #     return

        self._pub_objects.publish(Objects2d(objects=objects))


def main(args=None):
    rclpy.init(args=args)
    detector = Detector()
    rclpy.spin(detector)
    rclpy.shutdown()


if __name__ == '__main__':
    main()