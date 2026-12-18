/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

namespace robocar::vehicle
{
	class VehicleComponent : public robocar::Component
	{
	public:
		VehicleComponent(const std::string& name);

		void serve() override;

	private:
		// params
		uint64_t _can_steering_timeout = 100;
		uint64_t _can_speed_timeout = 100;
		uint64_t _can_brake_timeout = 100;
		uint64_t _input_timeout = 1000;
		double _act_smoothing = 0.33;
		double _act_threshold = 0.01;
		double _steering_safety_coef = 0.16;

		// status
		std::atomic<uint64_t> _loc_status = STATUS_NONE;
		std::atomic<uint64_t> _perception_status = STATUS_NONE;
		std::atomic<double> _velocity = 0.0;

		// steering safety
		double _min_steering_speed = 0.0;
		double _max_steering_speed = 0.0;
		int _sd_index = 0;
		std::vector<double> _steering_delta;
		uint64_t _prev_steering_stamp = 0;
		double _prev_steering = 0.0;

		// actuation
		std::mutex _m_a;
		msg::ActStatus _act_status;
		msg::ActCmd _act_control;
		msg::ActCmd _act_input;
		double _prev_act_steering = 0.0;
		double _prev_act_throttle = 0.0;
		double _prev_act_brake = 0.0;

		// publishers
		rclcpp::Publisher<msg::Vehicle>::SharedPtr _pub_vehicle;
		rclcpp::Publisher<msg::ActToggle>::SharedPtr _pub_act_toggle;
		rclcpp::Publisher<msg::ActCmd>::SharedPtr _pub_act_cmd;
		// subscribers
		rclcpp::Subscription<msg::AdToggle>::SharedPtr _sub_ad_toggle;
		rclcpp::Subscription<msg::ActStatus>::SharedPtr _sub_act_status;
		rclcpp::Subscription<msg::ActCmd>::SharedPtr _sub_input;
		rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr _sub_loc_status;
		rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr _sub_perception_status;
		rclcpp::Subscription<msg::ActCmd>::SharedPtr _sub_control;

		bool status_check(rclcpp::Time curr_time);
		void on_ad_toggle(const msg::AdToggle &ad_toggle);
		void on_act_status(const msg::ActStatus &act_status);
		void on_input(const msg::ActCmd &act_cmd);
		void on_loc_status(const std_msgs::msg::Int32 &status);
		void on_perception_status(const std_msgs::msg::Int32 &status);
		void on_control(const msg::ActCmd &act_cmd);
	};
}