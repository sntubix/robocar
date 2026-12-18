/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/map/map_component.h"
#include "robocar/core/geodesy.h"

#include <filesystem>
#include <fstream>

#include <nlohmann/json.hpp>

namespace robocar
{
	namespace map
	{

		MapComponent::MapComponent(const std::string& name) : robocar::Component(name)
		{
			// params
			this->declare_parameter("map", "");
			this->declare_parameter("waypoints_length", 15);
			this->declare_parameter("waypoints_interdistance", 0.3);
			this->declare_parameter("waypoints_interdistance_max", 15.0);
			this->declare_parameter("waypoints_delta", 0.5);
			this->declare_parameter("x_overlap_offset", 55.0);

			_map_filename = this->get_parameter("map").as_string();
			_waypoints_length = this->get_parameter("waypoints_length").as_int();
			if (_waypoints_length <= 0)
			{
				throw std::invalid_argument("'waypoints_length' must be > 0");
			}
			_waypoints_interdistance = this->get_parameter("waypoints_interdistance").as_double();
			if (_waypoints_interdistance <= 0.0)
			{
				throw std::invalid_argument("'waypoints_interdistance' must be > 0.0");
			}
			_waypoints_interdistance_max = this->get_parameter("waypoints_interdistance_max").as_double();
			if (_waypoints_interdistance_max <= 0.0)
			{
				throw std::invalid_argument("'waypoints_interdistance_max' must be > 0.0");
			}
			_waypoints_delta = this->get_parameter("waypoints_delta").as_double();
			if (_waypoints_delta <= 0.0)
			{
				throw std::invalid_argument("'waypoints_delta' must be > 0.0");
			}
			_x_overlap_offset = this->get_parameter("x_overlap_offset").as_double();
			if (_x_overlap_offset <= 0.0)
			{
				throw std::invalid_argument("'x_overlap_offset' must be > 0.0");
			}

			// init loc
			_loc.ref_lat = 0.0;
			_loc.ref_lon = 0.0;
			_loc.pose.position.x = 0.0;
			_loc.pose.position.y = 0.0;
			_loc.pose.position.z = 0.0;
			_loc.pose.orientation.x = 0.0;
			_loc.pose.orientation.y = 0.0;
			_loc.pose.orientation.z = 0.0;
			_loc.pose.orientation.w = 1.0;
			_loc.pitch = 0.0;
			_loc.yaw = 0.0;
			_loc.vel = 0.0;
			_loc.accel = 0.0;
			_loc.pos_rms = 0.0;

			// create path marker
			_path_marker.id = 0;
			_path_marker.header.stamp = this->get_clock()->now();
			_path_marker.header.frame_id = "map";
			_path_marker.action = visualization_msgs::msg::Marker::ADD;
			_path_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
			_path_marker.pose.orientation.w = 1.0;
			_path_marker.scale.x = 0.4;
			_path_marker.scale.y = 0.4;
			_path_marker.color.a = 0.5f;
			_path_marker.color.r = 0.7f;
			_path_marker.color.g = 0.7f;
			_path_marker.color.b = 0.7f;
			for (size_t i = 0; i < _path.waypoints.size(); i++)
			{
				geometry_msgs::msg::Point point;
				point.x = _path.waypoints[i].pos.x;
				point.y = _path.waypoints[i].pos.y;
				point.z = _path.waypoints[i].pos.z;
				_path_marker.points.push_back(point);
			}

			// waypoints marker
			_waypoints_marker.id = 0;
			_waypoints_marker.header.stamp = this->get_clock()->now();
			_waypoints_marker.header.frame_id = "map";
			_waypoints_marker.action = visualization_msgs::msg::Marker::ADD;
			_waypoints_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
			_waypoints_marker.pose.orientation.w = 1.0;
			_waypoints_marker.scale.x = 0.5;
			_waypoints_marker.scale.y = 0.5;
			_waypoints_marker.color.a = 0.5f;
			_waypoints_marker.color.r = 0.0f;
			_waypoints_marker.color.g = 0.0f;
			_waypoints_marker.color.b = 0.5f;

			// publishers
			_pub_waypoints = this->create_publisher<msg::Path>("map/waypoints", 1);
			_pub_path_marker = this->create_publisher<visualization_msgs::msg::Marker>("viz/map/path", 1);
			_pub_waypoints_marker = this->create_publisher<visualization_msgs::msg::Marker>("viz/map/waypoints", 1);
			// subscribers
			_sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
																	std::bind(&MapComponent::on_localization,
																			  this, std::placeholders::_1));
		}

		msg::Path MapComponent::load_waypoints(const std::string &filename, double ref_lat, double ref_lon)
		{
			msg::Path path;

			if (!std::filesystem::exists(filename))
				throw std::runtime_error("map file does not exist '" + filename + "'");

			// open file
			auto fs = std::ifstream(filename, std::ios::in);
			auto json_str = std::string((std::istreambuf_iterator<char>(fs)), std::istreambuf_iterator<char>());

			// parse file
			nlohmann::json map = nlohmann::json::parse(json_str);
			if (!map.is_object())
				throw std::runtime_error("unable to parse map file '" + filename + "'");

			// get features
			if (!map.contains("features"))
				throw std::runtime_error("expected member 'features' in map: " + filename);
			auto &features = map["features"];
			path.waypoints.resize(static_cast<int>(features.size()));

			// get points
			geodesy::Position _prev_pos = {0.0, 0.0};
			for (int i = 0; i < static_cast<int>(features.size()); i++)
			{
				auto &feature = features[i];

				// get properties
				if (!feature.contains("properties"))
					throw std::runtime_error("expected member 'properties' for waypoint: " + std::to_string(i));
				auto &properties = feature["properties"];

				// get waypoint index
				nlohmann::json id;
				if (properties.contains("id"))
					id = properties["id"];
				else if (properties.contains("name"))
					id = properties["name"];
				else if (properties.contains("Name"))
					id = properties["Name"];
				else
					throw std::runtime_error("expected member 'id' or 'name' for waypoint: " + std::to_string(i));

				int index = 0;
				if (id.is_number_integer())
					index = id.get<int>();
				else if (id.is_string())
					index = -robocar::utils::string2number<int>(id.get<std::string>());
				else
					throw std::runtime_error("invalid 'id' for waypoint: " + std::to_string(i));
				if (index < 0)
					index = std::abs(index);

				// check index
				if (index >= static_cast<int>(path.waypoints.size()))
				{
					throw std::runtime_error("out of range 'id' for waypoint: " + std::to_string(i));
				}

				// get coordinates
				if (!feature.contains("geometry") || !feature["geometry"].contains("coordinates"))
					throw std::runtime_error("invalid 'coordinates' for waypoint: " + std::to_string(i));
				auto &coord = feature["geometry"]["coordinates"];
				double latitude = coord[1].get<double>() * M_PI / 180.0;
				double longitude = coord[0].get<double>() * M_PI / 180.0;

				auto pos = geodesy::get_pos(latitude, longitude, ref_lat, ref_lon);
				path.waypoints[index].pos.x = pos.x();
				path.waypoints[index].pos.y = pos.y();
				path.waypoints[index].pos.z = 0.0;

				// get heading
				if (properties.contains("heading"))
				{
					double heading = (5 * M_PI / 2) - (properties["heading"].get<double>() * M_PI / 180.0);
					if (heading >= (2 * M_PI))
						heading -= (2 * M_PI);
					path.waypoints[index].yaw = heading;
				}
				else
				{
					// throw std::runtime_error("expected member 'heading' for waypoint: " + std::to_string(i));
					double dx = pos.x() - _prev_pos.x();
					double dy = pos.y() - _prev_pos.y();
					double heading = 0.0;
					if ((dx != 0.0) || (dy != 0.0))
					{
						heading = atan2(dy, dx);
					}

					path.waypoints[index].yaw = heading;
					if (index > 0)
					{
						path.waypoints[index - 1].yaw = heading;
					}
				}
				_prev_pos = pos;

				// get speed
				double velocity = 0.0;
				if (properties.contains("speed"))
				{
					velocity = properties["speed"].get<double>();
        		}
				else if (properties.contains("Field_4"))
				{
					auto str = properties["Field_4"].get<std::string>();
					std::string speed_str(str);
					speed_str = speed_str.substr(7, speed_str.length());
					for (size_t i = 0; i < 4; i++)
						speed_str.pop_back();
					// convert from mph to m/s
					velocity = robocar::utils::string2number<double>(speed_str) * 0.44704;
				}
				else
				{
					throw std::runtime_error("expected member 'speed' for waypoint: " + std::to_string(i));
				}

				if (velocity < 0.0)
					throw std::runtime_error("velocity limit < 0 for waypoint: " + std::to_string(i));
				if (velocity == 0.0)
					RCLCPP_WARN(this->get_logger(), "velocity limit is 0 for waypoint: %d", i);

				path.waypoints[index].vel = velocity;

				// check traffic light
				if (properties.contains("traffic_light"))
				{
					path.waypoints[index].tfl = properties["traffic_light"].get<bool>();
					if (properties.contains("traffic_light_right"))
					{
						path.waypoints[index].tfl_right = properties["traffic_light_right"].get<bool>();
					}
					else
					{
						path.waypoints[index].tfl_right = true;
					}
				}
				else
				{
					path.waypoints[index].tfl = false;
					path.waypoints[index].tfl_right = false;
				}
			}

			fs.close();
			RCLCPP_INFO(this->get_logger(), "waypoints loaded: %zu", path.waypoints.size());

			return path;
		}

		void MapComponent::serve()
		{
			// check path reload
			msg::Localization loc;
			{
				std::lock_guard<std::mutex> lock(_mtx);

				loc = _loc;
				if (_reload_path)
				{
					// reload path
					_path = load_waypoints(_map_filename, loc.ref_lat, loc.ref_lon);

					// update path marker
					_path_marker.points.clear();
					for (size_t i = 0; i < _path.waypoints.size(); i++)
					{
						geometry_msgs::msg::Point point;
						point.x = _path.waypoints[i].pos.x;
						point.y = _path.waypoints[i].pos.y;
						point.z = _path.waypoints[i].pos.z;
						_path_marker.points.push_back(point);
					}

					_reload_path = false;
				}
			}

			// check path
			if (_path.waypoints.empty())
			{
				return;
			}

			static size_t frame_counter = 0;
			msg::Path waypoints;
			{
				frame_counter = get_closest_waypoint(_path, frame_counter, loc);
				const size_t starting_counter = frame_counter;
				size_t tmp_index = frame_counter;

				msg::MapWaypoint p;
				p.pos.x = loc.pose.position.x;
				p.pos.y = loc.pose.position.y;
				p.pos.z = loc.pose.position.z;
				double Dx = 0.0, Dy = 0.0, Dz = 0.0;
				do
				{
					auto c = _path.waypoints[tmp_index];
					double dx = std::abs(c.pos.x - p.pos.x);
					double dy = std::abs(c.pos.y - p.pos.y);
					double dz = std::abs(c.pos.z - p.pos.z);
					double edist = std::sqrt((dx * dx) + (dy * dy) + (dz * dz));

					if (((edist >= _waypoints_interdistance) || (waypoints.waypoints.size() == 0)) && (edist <= _waypoints_interdistance_max))
					{
						if ((Dx != 0.0 && dx < Dx - _x_overlap_offset) || (Dy != 0.0 && dy < Dy - _x_overlap_offset) || (Dz != 0.0 && dz < Dz - _x_overlap_offset))
							break;
						waypoints.waypoints.push_back(c);

						p = c;
						Dx = dx;
						Dy = dy;
						Dz = dz;
					}

					tmp_index = (tmp_index + 1) % _path.waypoints.size();
				} while (waypoints.waypoints.size() < _waypoints_length && tmp_index != starting_counter);
			}

			msg::Path waypoints_lane;
			for (int i = 0; i < (int(waypoints.waypoints.size()) - 1); i++)
			{
				msg::MapWaypoint waypoint = waypoints.waypoints[i];

				// remove waypoints behind vehicle
				double x_v = std::cos(loc.yaw) * waypoint.pos.x + std::sin(loc.yaw) * waypoint.pos.y
							 - std::cos(loc.yaw) * loc.pose.position.x - std::sin(loc.yaw) * loc.pose.position.y;
				if (x_v <= 0.0)
				{
					continue;
				}

				double x_0 = waypoint.pos.x;
				double y_0 = waypoint.pos.y;
				double z_0 = waypoint.pos.z;
				double x_1 = waypoints.waypoints[i + 1].pos.x;
				double y_1 = waypoints.waypoints[i + 1].pos.y;
				double z_1 = waypoints.waypoints[i + 1].pos.z;
				double dx = x_1 - x_0;
				double dy = y_1 - y_0;
				double dz = z_1 - z_0;
				double velocity = waypoint.vel;

				// distance between the two waypoints to interpolate
				double d = 0.0;
				double d_max = std::sqrt((dx * dx) + (dy * dy) + (dz * dz));
				if (d_max == 0.0)
					continue;

				// unit direction vector
				double ux = dx / d_max;
				double uy = dy / d_max;
				double uz = dz / d_max;
				// unit velocity
				double uv = (waypoints.waypoints[i + 1].vel - velocity) / d_max;

				while (d < d_max)
				{
					// create new waypoint
					msg::MapWaypoint waypoint_int;
					waypoint_int.pos.x = x_0;
					waypoint_int.pos.y = y_0;
					waypoint_int.pos.z = z_0;
					waypoint_int.yaw = waypoint.yaw;
					waypoint_int.vel = velocity;
					// traffic light only for the first waypoint
					if (d == 0.0)
					{
						waypoint_int.tfl = waypoint.tfl;
						waypoint_int.tfl_right = waypoint.tfl_right;
					}
					else
					{
						waypoint_int.tfl = false;
						waypoint_int.tfl_right = false;
					}
					// add waypoint
					waypoints_lane.waypoints.push_back(waypoint_int);

					// interpolation
					x_0 += _waypoints_delta * ux;
					y_0 += _waypoints_delta * uy;
					z_0 += _waypoints_delta * uz;
					velocity += _waypoints_delta * uv;
					d += _waypoints_delta;
				}
			}

			// publish path
			waypoints_lane.header.stamp = loc.header.stamp;
			waypoints_lane.header.frame_id = "map";
			_pub_waypoints->publish(waypoints_lane);

			// publish path marker
			_path_marker.header.stamp = loc.header.stamp;
			_pub_path_marker->publish(_path_marker);

			// publish waypoints marker
			if (waypoints_lane.waypoints.size() > 0)
			{
				_waypoints_marker.header.stamp = loc.header.stamp;

				if (waypoints_lane.waypoints.size() > 1)
				{
					_waypoints_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
				}
				else
				{
					_waypoints_marker.type = visualization_msgs::msg::Marker::POINTS;
				}

				_waypoints_marker.points.clear();
				for (size_t i = 0; i < waypoints_lane.waypoints.size(); i++)
				{
					geometry_msgs::msg::Point point;
					point.x = waypoints_lane.waypoints[i].pos.x;
					point.y = waypoints_lane.waypoints[i].pos.y;
					point.z = waypoints_lane.waypoints[i].pos.z;
					_waypoints_marker.points.push_back(point);
				}

				_pub_waypoints_marker->publish(_waypoints_marker);
			}
		}

		size_t MapComponent::get_closest_waypoint(const msg::Path& path, size_t frame_counter,
												  const msg::Localization& loc)
		{
			// check path
			if (path.waypoints.empty())
			{
				return 0;
			}

			size_t tmp_index = frame_counter;
			double abs_error_i, temp_error = 999999999999.9;
			size_t counter = 0;
			while (counter < path.waypoints.size())
			{
				auto p = path.waypoints[frame_counter];

				double dx = p.pos.x - loc.pose.position.x;
				double dy = p.pos.y - loc.pose.position.y;
				double dz = p.pos.z - loc.pose.position.z;
				abs_error_i = std::sqrt((dx * dx) + (dy * dy) + (dz * dz));
				if (abs_error_i <= temp_error)
				{
					tmp_index = frame_counter;
					temp_error = abs_error_i;
				}

				frame_counter = (frame_counter + 1) % path.waypoints.size();
				counter++;
			}
			return tmp_index;
		}

		void MapComponent::on_localization(const msg::Localization &loc)
		{
			std::lock_guard<std::mutex> lock(_mtx);

			if ((loc.ref_lat != _loc.ref_lat) || (loc.ref_lon != _loc.ref_lon))
			{
				_reload_path = true;
			}

			_loc = loc;
		}

	} // namespace map
} // namespace robocar