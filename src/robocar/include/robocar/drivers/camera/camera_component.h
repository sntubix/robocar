/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include <image_transport/image_transport.hpp>

#include <opencv2/opencv.hpp>

namespace robocar::drivers::camera
{
	class CameraComponent : public robocar::Component
	{
	public:
		CameraComponent(const std::string& name);

		void serve() override;

	private:
		// params
		int _cam_front_id = 0;
		int _cam_front_width = 1920;
		int _cam_front_height = 1080;
		bool _cam_front_flip = false;
		int _cam_cabin_id = 1;
		int _cam_cabin_width = 1920;
		int _cam_cabin_height = 1080;
		bool _cam_cabin_flip = false;

		cv::VideoCapture _cam_front;
		cv::VideoCapture _cam_cabin;

		std::mutex _mtx;
		rclcpp::Time _cam_front_stamp;
		rclcpp::Time _cam_cabin_stamp;

		// publishers
		image_transport::Publisher _pub_cam_front;
		image_transport::Publisher _pub_cam_cabin;

		bool open(cv::VideoCapture& cap, int id, int width, int height);
		void capture();
	};
}