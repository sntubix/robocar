/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

namespace robocar::drivers::actuator
{
	class ActuatorComponent : public robocar::Component
	{
	public:
		ActuatorComponent(const std::string& name);
		~ActuatorComponent();

		void serve() override;

	private:
		// params
		std::string _can_dev = "can0";
		double _steering_ratio = 15.7;
		double _steering_speed = 320.0;

		void on_act_toggle(const msg::ActToggle &act_toggle);
		void on_act_cmd(const msg::ActCmd &act_cmd);

		// publisher
		rclcpp::Publisher<msg::ActStatus>::SharedPtr _pub_act_status;
		// subscribers
		rclcpp::CallbackGroup::SharedPtr _cg_act_toggle;
		rclcpp::CallbackGroup::SharedPtr _cg_act_cmd;
		rclcpp::Subscription<msg::ActToggle>::SharedPtr _sub_act_toggle;
		rclcpp::Subscription<msg::ActCmd>::SharedPtr _sub_act_cmd;
	};
}