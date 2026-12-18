/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/map/mapping_component.h"

#include <nlohmann/json.hpp>

namespace robocar
{
	namespace map
	{

		MappingComponent::MappingComponent(const std::string& name) : robocar::Component(name)
		{
			// params
			this->declare_parameter("waypoints_interval", 1.0);

			_waypoints_interval = this->get_parameter("waypoints_interval").as_double();
			if (_waypoints_interval <= 0.0)
			{
				throw std::invalid_argument("'waypoints_interval' must be > 0.0");
			}

			// publishers
			_pub_toggle = this->create_publisher<msg::Mapping>("mapping/toggle", 1);
			_pub_status = this->create_publisher<msg::Mapping>("mapping/status", 1);
			// subscribers
			_sub_toggle = this->create_subscription<msg::Mapping>("mapping/toggle", 1,
																  std::bind(&MappingComponent::on_toggle,
																			this, std::placeholders::_1));
			_sub_gnss = this->create_subscription<msg::GNSS>("sensors/gnss", 1,
															 std::bind(&MappingComponent::on_gnss,
																	   this, std::placeholders::_1));

			_prev_gnss.header.stamp = rclcpp::Time(0);
			_prev_gnss.lat = 0.0;
			_prev_gnss.lon = 0.0;
			_prev_gnss.altitude = 0.0;
			_prev_gnss.roll = 0.0;
			_prev_gnss.pitch = 0.0;
			_prev_gnss.heading = 0.0;
			_prev_gnss.velocity_north = 0.0;
			_prev_gnss.velocity_east = 0.0;
			_prev_gnss.velocity_down = 0.0;
			_prev_gnss.velocity = 0.0;
			_prev_gnss.angular_rate_x = 0.0;
			_prev_gnss.angular_rate_y = 0.0;
			_prev_gnss.angular_rate_z = 0.0;
			_prev_gnss.accel_x = 0.0;
			_prev_gnss.accel_y = 0.0;
			_prev_gnss.accel_z = 0.0;
			_prev_gnss.pos_rms = 0.0;
			_prev_gnss.sigma_x = 0.0;
			_prev_gnss.sigma_y = 0.0;
			_prev_gnss.sigma_z = 0.0;
		}

		void MappingComponent::serve()
		{
			std::lock_guard<std::mutex> lock(_mtx);
			flush_queue();
		}

		void MappingComponent::flush_queue()
		{
    		while (!_queue.empty())
    		{
        		auto gnss = std::move(_queue.front());
        		_queue.pop_front();

        		// feature
        		nlohmann::json feature;
        		feature["type"] = "Feature";

        		// properties
        		nlohmann::json properties;
        		properties["name"] = _counter;
        		properties["latitude"] = gnss.lat;
        		properties["longitude"] = gnss.lon;
				properties["altitude"] = gnss.altitude;
        		properties["heading"] = gnss.heading;
        		properties["speed"] = gnss.velocity;
        		feature["properties"] = properties;

        		// geometry
        		nlohmann::json geometry;
        		geometry["type"] = "Point";

        		// coordinates
        		nlohmann::json coordinates = nlohmann::json::array();
        		coordinates.push_back(gnss.lon);
        		coordinates.push_back(gnss.lat);
        		geometry["coordinates"] = coordinates;
        		feature["geometry"] = geometry;

        		// write to file
        		if (_file)
        		{
            		std::string output = feature.dump();
            		std::fwrite(output.c_str(), sizeof(char), output.size(), _file);
            		std::fwrite(",", sizeof(char), 1, _file);
        		}
        		_counter++;
    		}
		}

		double MappingComponent::compute_dist(const msg::GNSS &gnss_a, const msg::GNSS &gnss_b)
		{
			const double earth_radius = 6378137.0;
			double lat_a = gnss_a.lat * M_PI / 180.0;
			double lon_a = gnss_a.lon * M_PI / 180.0;
			double lat_b = gnss_b.lat * M_PI / 180.0;
			double lon_b = gnss_b.lon * M_PI / 180.0;

			// haversine formula
			double sqrt = std::sqrt(std::pow(sin((lat_b - lat_a) / 2.0), 2.0) + cos(lat_a) * cos(lat_b) * std::pow(sin((lon_b - lon_a) / 2.0), 2.0));
			return 2 * earth_radius * asin(sqrt);
		}

		void MappingComponent::on_toggle(const msg::Mapping &mapping)
		{
			if ((_mapping) && (!mapping.status))
			{
				{
					std::lock_guard<std::mutex> lock(_mtx);

					// flush queue before closing file
					flush_queue();

					// close file
					auto str = std::string("]}");
					if (_counter > 0)
					{
						std::fseek(_file, -1 * sizeof(char), SEEK_END);
					}
					std::fwrite(str.c_str(), sizeof(char), str.size(), _file);
					std::fclose(_file);

					// stop mapping
					_mapping = false;
				}

				// publish status
				auto m_status = mapping;
				m_status.status = _mapping;
				_pub_status->publish(m_status);
				RCLCPP_INFO(this->get_logger(), "saved map file to '%s'", _filename.c_str());
			}

			if ((!_mapping) && (mapping.status))
			{
				{
					std::lock_guard<std::mutex> lock(_mtx);

					// open file
					_filename = mapping.filename.data;
					_file = std::fopen(_filename.c_str(), "w");
					if (!_file)
					{
						throw std::runtime_error("unable to save map to '" + _filename + "'");
					}

					// init
					auto str = std::string("{\"type\":\"FeatureCollection\",\"features\":[");
					std::fwrite(str.c_str(), sizeof(char), str.size(), _file);
					_queue.clear();
					_counter = 0;
					_mapping = true;
				}

				// publish status
				auto m_status = mapping;
				m_status.status = _mapping;
				_pub_status->publish(m_status);
				RCLCPP_INFO(this->get_logger(), "starting map recording");
			}
		}

		void MappingComponent::on_gnss(const msg::GNSS &gnss)
		{
			if (_mapping)
			{
				if (gnss.pos_rms > 1.0)
				{
					RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
										 "skipping inaccurate GNSS data (pos_rms: %.2f)", gnss.pos_rms);
					return;
				}

				if (compute_dist(gnss, _prev_gnss) >= _waypoints_interval)
				{
					std::lock_guard<std::mutex> lock(_mtx);
					_queue.push_back(gnss);
					_prev_gnss = gnss;
				}
			}
		}

	} // namespace map
} // namespace robocar