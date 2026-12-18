/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include <deque>

namespace robocar
{
	namespace map
	{

		class MappingComponent : public robocar::Component
		{
		public:
			MappingComponent(const std::string& name);

			void serve() override;

		private:
			// params
			double _waypoints_interval = 1.0;

			bool _mapping = false;
			msg::GNSS _prev_gnss;
			std::mutex _mtx;
			size_t _counter = 0;
			std::deque<msg::GNSS> _queue;
			std::FILE *_file;
			std::string _filename = "";

			// publishers
			rclcpp::Publisher<msg::Mapping>::SharedPtr _pub_toggle;
			rclcpp::Publisher<msg::Mapping>::SharedPtr _pub_status;
			// subscribers
			rclcpp::Subscription<msg::Mapping>::SharedPtr _sub_toggle;
			rclcpp::Subscription<msg::GNSS>::SharedPtr _sub_gnss;

			void flush_queue();
			double compute_dist(const msg::GNSS &gnss_a, const msg::GNSS &gnss_b);

			void on_toggle(const msg::Mapping &mapping);
			void on_gnss(const msg::GNSS &gnss);
		};

	} // namespace map
} // namespace robocar