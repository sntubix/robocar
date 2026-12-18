/*
 * MIT License
 * Copyright (c) 2026 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include <visualization_msgs/msg/marker_array.hpp>

#include <boost/process/v1/child.hpp>

namespace robocar
{
	namespace map
	{

		class RoutingComponent : public robocar::Component
		{
		public:
			RoutingComponent(const std::string& name);
			~RoutingComponent();

			void serve() override;

		private:
			// params
			int _osrm_port = 0;
			double _dest_lat = 0.0;
			double _dest_lon = 0.0;

			double _ref_lat = 0.0;
			double _ref_lon = 0.0;
			std::unique_ptr<boost::process::v1::child> _osrm_proc;
			std::mutex _mtx;
			msg::Localization _loc;
			// markers
			visualization_msgs::msg::Marker _route_marker;

			// publishers
			rclcpp::Publisher<msg::Path>::SharedPtr _pub_route;
			rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr _pub_route_marker;
			// subscribers
			rclcpp::Subscription<msg::Localization>::SharedPtr _sub_loc;

			void on_localization(const msg::Localization &loc);
		};

	} // namespace map
} // namespace robocar