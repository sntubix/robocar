/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/logging/logging_component.h"
#include "robocar/core/geodesy.h"

namespace robocar
{
	namespace logging
	{

		LoggingComponent::LoggingComponent(const std::string& name) : robocar::Component(name)
		{
			// subscribers
			_sub_vehicle = this->create_subscription<msg::Vehicle>("vehicle/status", 1,
																   std::bind(&LoggingComponent::on_vehicle,
																			 this, std::placeholders::_1));
			_sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
																	std::bind(&LoggingComponent::on_localization,
																			  this, std::placeholders::_1));
			_sub_control_log = this->create_subscription<msg::Logging>("control/logging", 1,
																	   std::bind(&LoggingComponent::on_log,
																				 this, std::placeholders::_1));
		}

		LoggingComponent::~LoggingComponent()
		{
			std::lock_guard<std::mutex> lock(_mtx);
			_file.flush();
			_file.close();
		}

		void LoggingComponent::write_entry(const nlohmann::json& entry)
		{
			std::string entry_str = entry.dump() + "\n";

        	{
				std::lock_guard<std::mutex> lock(_mtx);

				// check file size
				if ((_file_size + entry_str.size()) > MAX_FILE_SIZE)
    			{
					if (_file.is_open())
					{
						_file.close();
					}

					_file_index++;
					if (_file_index > MAX_FILE_INDEX)
					{
						_file_index = 0;
					}
    			}

				// open file
				if (!_file.is_open())
				{
					_file.open("robocar_log." + std::to_string(_file_index) + ".ndjson", std::ios::trunc);
					_file_size = 0;
				}

				// write to file
				_file << entry_str;
				_file_size += entry_str.size();
			}
		}

		void LoggingComponent::serve()
		{
			std::lock_guard<std::mutex> lock(_mtx);
			_file.flush();
		}

		void LoggingComponent::on_log(const msg::Logging &log)
		{
			if (!_ad_engaged)
			{
				return;
			}

			if (log.name.size() != log.value.size())
			{
				RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "invalid log, name and value sizes do not match");
				return;
			}

			nlohmann::json json_entry;

			// add timestamp
			json_entry["timestamp"] = robocar::utils::ros_to_unix_ms_time(log.header.stamp);

			// add values
			for (size_t i = 0; i < log.name.size(); i++)
			{
				if (log.name[i].data == "")
				{
					RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "invalid log, name cannot be empty");
					continue;
				}

				json_entry[log.name[i].data] = log.value[i];
			}

			// write entry
			write_entry(json_entry);
		}

		void LoggingComponent::on_vehicle(const msg::Vehicle &vehicle)
		{
			if (_ad_engaged && !vehicle.ad_engaged)
			{
				_ad_engaged = vehicle.ad_engaged;
				{
					// flush
					std::lock_guard<std::mutex> lock(_mtx);
					_file.flush();
				}
			}
			else
			{
				_ad_engaged = vehicle.ad_engaged;
			}
		}

		void LoggingComponent::on_localization(const msg::Localization &loc)
		{
			if (!_ad_engaged)
			{
				return;
			}

			nlohmann::json json_entry;

			// add timestamp
			json_entry["timestamp"] = robocar::utils::ros_to_unix_ms_time(loc.header.stamp);

			// add values
			auto coord = robocar::geodesy::get_coord(loc.pose.position.x, loc.pose.position.y, loc.ref_lat, loc.ref_lon);
			json_entry["lat"] = coord.lat();
			json_entry["lon"] = coord.lon();

        	// write entry
			write_entry(json_entry);
		}

	} // namespace logging
} // namespace robocar