import os, time, glob
import argparse
import cv2
import numpy as np


def cap(cam_index: int, cal_dir: str, nb_cap: int):
    # create save directory if it doesn't exist
    if not os.path.exists(cal_dir):
        os.makedirs(cal_dir)

    # init capture
    cap = cv2.VideoCapture(cam_index)
    if not cap.isOpened():
        print(f"could not open camera at index {cam_index}")
        return

    image_counter = 0
    while image_counter < nb_cap:
        print("4")
        time.sleep(1)
        print("3")
        time.sleep(1)
        print("2")
        time.sleep(1)
        print("1")
        time.sleep(1)

        ret, frame = cap.read()
        if not ret:
            print("failed to capture frame, exiting...")
            break

        # save the captured image
        file_path = f"{cal_dir}/{image_counter}.png"
        cv2.imwrite(file_path, frame)
        print(f"saved {file_path}")
        image_counter += 1


def cal(cal_dir: str, in_width: float, in_height: float, cb_size: float):
    # termination criteria
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    # init object points
    obj_p = np.zeros((in_width * in_height, 3), np.float32)
    obj_p[:, :2] = np.mgrid[0:in_width, 0:in_height].T.reshape(-1, 2)
    obj_p *= cb_size

    obj_points = [] # 3D points in real world space
    img_points = [] # 2D points in image plane

    gray = None
    image_files = glob.glob(f"{cal_dir}/[0-9]*.png")
    for file in image_files:
        img = cv2.imread(file)
        if img is None:
            print(f"failed to read {file}")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        # find the chess board corners
        # ret, corners = cv2.findChessboardCorners(gray, (in_width, in_height),
        #                                          cv2.CALIB_CB_ADAPTIVE_THRESH
        #                                          | cv2.CALIB_CB_NORMALIZE_IMAGE
        #                                          | cv2.CALIB_CB_FAST_CHECK)
        ret, corners = cv2.findChessboardCorners(gray, (in_width, in_height), None)
        #print(ret)

        # add points if corners found
        if ret == True:
            obj_points.append(obj_p)
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            img_points.append(corners2)

            # draw and save corners
            cv2.drawChessboardCorners(img, (in_width, in_height), corners2, ret)
            cv2.imwrite(f"{cal_dir}/c_{os.path.basename(file).split('/')[-1]}", img)

    if gray is None:
        print("calibration failed, unable to find chessboard corners")

    ret, mat, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, img_points, gray.shape[::-1], None, None)
    if ret:
        print("camera matrix")
        print(mat)
        print("distortion coefficients")
        print(dist)

        calib_file = f"{cal_dir}/cam_calib.npz"
        np.savez(calib_file, mat=mat, dist=dist, rvecs=rvecs, tvecs=tvecs)
        print(f"saved {calib_file}")
    else:
        print("calibration failed")


def main():
    parser = argparse.ArgumentParser(description="Camera calibration")
    parser.add_argument("mode", choices=["cap", "cal", "full"])
    parser.add_argument("--cam_id", type=int, default=0, help="camera index")
    parser.add_argument("--cal_dir", type=str, default="cam_calib", help="calibration files directory")
    parser.add_argument("--nb_cap", type=int, default=15, help="number of calibration images to capture")
    parser.add_argument("--in_width", type=int, default=9, help="checkerboard width")
    parser.add_argument("--in_height", type=int, default=7, help="checkerboard height")
    parser.add_argument("--cb_size", type=float, default=20.0, help="checkerboard square size")
    args = parser.parse_args()

    if args.nb_cap <= 0:
        raise ValueError("nb_cap must be > 0")
    if args.in_width <= 0:
        raise ValueError("in_width must be > 0")
    if args.in_height <= 0:
        raise ValueError("in_height must be > 0")
    if args.cb_size <= 0.0:
        raise ValueError("cb_size must be > 0.0")

    if (args.mode == "cap") or (args.mode == "full"):
        cap(args.cam_id, args.cal_dir, args.nb_cap)

    if (args.mode == "cal") or (args.mode == "full"):
        cal(args.cal_dir, args.in_width, args.in_height, args.cb_size)


if __name__ == "__main__":
    main()
