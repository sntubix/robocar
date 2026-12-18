/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"

#include <fstream>

#include <nlohmann/json.hpp>

namespace robocar
{
	namespace logging
	{

		class LoggingComponent : public robocar::Component
		{
		public:
			LoggingComponent(const std::string& name);
			~LoggingComponent();

			void serve() override;

		private:
			const size_t MAX_FILE_INDEX = 1;
			const size_t MAX_FILE_SIZE = 5 * 1024 * 1024;

			std::mutex _mtx;
			size_t _file_index = 0;
			size_t _file_size = 0;
			std::ofstream _file;
			std::atomic<bool> _ad_engaged{false};

			// subscribers
			rclcpp::Subscription<msg::Vehicle>::SharedPtr _sub_vehicle;
			rclcpp::Subscription<msg::Localization>::SharedPtr _sub_loc;
			rclcpp::Subscription<msg::Logging>::SharedPtr _sub_control_log;

			void write_entry(const nlohmann::json& entry);

			void on_log(const msg::Logging &log);
			void on_vehicle(const msg::Vehicle &vehicle);
			void on_localization(const msg::Localization &loc);
		};

	} // namespace logging
} // namespace robocar