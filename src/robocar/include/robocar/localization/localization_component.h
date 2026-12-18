/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include <tf2_ros/transform_broadcaster.hpp>

namespace robocar::localization
{
	class LocalizationComponent : public robocar::Component
	{
	public:
		LocalizationComponent(const std::string& name);

		void serve() override;

	private:
		// params
		uint64_t _gnss_timeout = 500;
		double _max_gnss_uncertainty = 0.5;

		std::mutex _mtx;
		uint64_t _gnss_stamp = 0;
		double _gnss_uncertainty = 0.0;

		// reference
		bool _ref_set = false;
		double _ref_lat = 0.0;
		double _ref_lon = 0.0;

		// transform
		std::shared_ptr<tf2_ros::TransformBroadcaster> _tf_broadcaster;

		// publisher
		rclcpp::Publisher<msg::Localization>::SharedPtr _pub_loc;
		// subscriber
		rclcpp::Subscription<msg::GNSS>::SharedPtr _sub_gnss;

		void on_gnss(const msg::GNSS &gnss);
	};
}