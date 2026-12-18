/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include <visualization_msgs/msg/marker_array.hpp>

namespace robocar
{
	namespace map
	{

		class MapComponent : public robocar::Component
		{
		public:
			MapComponent(const std::string& name);

			void serve() override;

		private:
			// params
			std::string _map_filename = "";
			size_t _waypoints_length = 10;
			double _waypoints_interdistance = 1.0;
			double _waypoints_interdistance_max = 8.0;
			double _waypoints_delta = 0.5;
			double _x_overlap_offset = 0.7;

			std::mutex _mtx;
			bool _reload_path = true;
			msg::Path _path;
			msg::Localization _loc;
			// markers
			visualization_msgs::msg::Marker _path_marker;
			visualization_msgs::msg::Marker _waypoints_marker;

			// publishers
			rclcpp::Publisher<msg::Path>::SharedPtr _pub_waypoints;
			rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr _pub_path_marker;
			rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr _pub_waypoints_marker;
			// subscribers
			rclcpp::Subscription<msg::Localization>::SharedPtr _sub_loc;

			msg::Path load_waypoints(const std::string &filename, double ref_lat, double ref_lon);
			size_t get_closest_waypoint(const msg::Path& path, size_t frame_counter,
										const msg::Localization& loc);

			void on_localization(const msg::Localization &loc);
		};

	} // namespace map
} // namespace robocar