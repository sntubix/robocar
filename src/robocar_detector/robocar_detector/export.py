#!/usr/bin/python3

# Copyright (c) 2024 University of Luxembourg, MIT License

from ultralytics import YOLO


YOLO("src/robocar_detector/models/yolo11s.pt").export(format="openvino")
YOLO("src/robocar_detector/models/tfl_m.pt").export(format="openvino")
