/*
 * MIT License
 * Copyright (c) 2026 University of Luxembourg
 */

#include "robocar/map/routing_component.h"
#include "robocar/core/geodesy.h"

#include <nlohmann/json.hpp>
#include <curl/curl.h>

namespace robocar
{
	namespace map
	{

		RoutingComponent::RoutingComponent(const std::string& name) : robocar::Component(name)
		{
			// params
			this->declare_parameter("osrm_port", 6000);
			this->declare_parameter("dest_lat", 49.594112);
			this->declare_parameter("dest_lon", 6.147677);

			_osrm_port = this->get_parameter("osrm_port").as_int();
    		if (_osrm_port < 0)
    		{
        		throw std::invalid_argument("'osrm_port' must be >= 0");
    		}
			_dest_lat = this->get_parameter("dest_lat").as_double();
			if ((_dest_lat < -90.0) || (_dest_lat > 90.0))
			{
				throw std::invalid_argument("'dest_lat' must belong to [-90.0, 90.0]");
			}
			_dest_lon = this->get_parameter("dest_lon").as_double();
			if ((_dest_lon < -180.0) || (_dest_lon > 180.0))
			{
				throw std::invalid_argument("'dest_lon' must belong to [-180.0, 180.0]");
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
			_loc.roll = 0.0;
			_loc.pitch = 0.0;
			_loc.yaw = 0.0;
			_loc.vel = 0.0;
			_loc.accel = 0.0;
			_loc.pos_rms = 0.0;

			// create route marker
			_route_marker.id = 0;
			_route_marker.header.stamp = this->get_clock()->now();
			_route_marker.header.frame_id = "map";
			_route_marker.action = visualization_msgs::msg::Marker::ADD;
			_route_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
			_route_marker.pose.orientation.w = 1.0;
			_route_marker.scale.x = 0.4;
			_route_marker.scale.y = 0.4;
			_route_marker.color.a = 0.5f;
			_route_marker.color.r = 0.7f;
			_route_marker.color.g = 0.7f;
			_route_marker.color.b = 0.7f;

			// publishers
			_pub_route = this->create_publisher<msg::Path>("map/route", 1);
			_pub_route_marker = this->create_publisher<visualization_msgs::msg::Marker>("viz/map/route", 1);
			// subscribers
			_sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
																	std::bind(&RoutingComponent::on_localization,
																			  this, std::placeholders::_1));
		}

		RoutingComponent::~RoutingComponent()
		{
			if (_osrm_proc)
			{
				_osrm_proc->terminate();
				_osrm_proc->wait();
			}
		}

		static size_t write_callback(void* contents, size_t size, size_t nmemb, std::string* s)
		{
			size_t total = size * nmemb;
			s->append((char*)contents, total);
			return total;
		}

		static std::vector<std::pair<double,double>> decode_polyline(const std::string& encoded)
		{
    		std::vector<std::pair<double,double>> points;
    		int index = 0, len = encoded.size();
    		int lat = 0, lon = 0;

    		while (index < len) {
        		int b, shift = 0, result = 0;
        		do {
            		b = encoded[index++] - 63;
            		result |= (b & 0x1f) << shift;
            		shift += 5;
        		} while (b >= 0x20);

        		int dlat = ((result & 1) ? ~(result >> 1) : (result >> 1));
        		lat += dlat;

        		shift = 0;
        		result = 0;
        		do {
            		b = encoded[index++] - 63;
            		result |= (b & 0x1f) << shift;
            		shift += 5;
        		} while (b >= 0x20);

        		int dlon = ((result & 1) ? ~(result >> 1) : (result >> 1));
        		lon += dlon;

        		points.emplace_back(lat * 1e-5, lon * 1e-5);
    		}

    		return points;
		}

		static std::string num_to_enum(int num)
		{
			std::string enum_str = std::to_string(num);

			switch (num)
			{
				case 1:
				{
					enum_str = "first";
					break;
				}
				case 2:
				{
					enum_str = "second";
					break;
				}
				case 3:
				{
					enum_str = "third";
					break;
				}
				case 4:
				{
					enum_str = "fourth";
					break;
				}
				case 5:
				{
					enum_str = "fifth";
					break;
				}
				case 6:
				{
					enum_str = "sixth";
					break;
				}
				case 7:
				{
					enum_str = "seventh";
					break;
				}
				case 8:
				{
					enum_str = "eighth";
					break;
				}
				case 9:
				{
					enum_str = "ninth";
					break;
				}
				case 10:
				{
					enum_str = "tenth";
					break;
				}
				default:
					break;
			}

			return enum_str;
		}

		static const std::string DEFAULT_INSTR = "continue straight";

		static std::string maneuver_to_instruction(const std::string& type,
												   const std::string& modifier,
												   int exit_num)
		{
    		std::string mod = modifier;
			std::transform(mod.begin(), mod.end(), mod.begin(), ::tolower);
    		std::string instr = "";

    		// ---- TURN ----
    		if (type == "turn")
			{
        		if (!mod.empty())
            		instr = "turn " + mod;
        		else
            		instr = "turn";
    		}

    		// ---- NEW NAME ----
    		else if (type == "new name")
			{
        		if (!mod.empty())
            		instr = "continue " + mod;
        		else
            		instr = DEFAULT_INSTR;
    		}

    		// ---- CONTINUE ----
    		else if (type == "continue")
			{
        		if (!mod.empty())
            		instr = "continue " + mod;
        		else
            		instr = DEFAULT_INSTR;
    		}

    		// ---- DEPART ----
    		else if (type == "depart")
			{
        		if (!mod.empty())
            		instr = "head " + mod;
        		else
            		instr = "head straight";
    		}

    		// ---- ARRIVE ----
    		else if (type == "arrive")
			{
        		if (!mod.empty())
           			instr = "you have arrived, on the " + mod;
        		else
            		instr = "you have arrived";
    		}

    		// ---- MERGE ----
    		else if (type == "merge")
			{
        		if (!mod.empty())
            		instr = "merge " + mod;
        		else
            		instr = "merge";
    		}

    		// ---- ON RAMP ----
    		else if (type == "on ramp")
			{
        		instr = "take the ramp";
        		if (!mod.empty())
					instr += " on the " + mod;
    		}

    		// ---- OFF RAMP ----
    		else if (type == "off ramp")
			{
        		instr = "take the exit";
        		if (!mod.empty())
					instr += " on the " + mod;
    		}

    		// ---- FORK ----
    		else if (type == "fork")
			{
        		if (!mod.empty())
            		instr = "keep " + mod + " at the fork";
        		else
            		instr = "keep at the fork";
    		}

    		// ---- END OF ROAD ----
    		else if (type == "end of road")
			{
        		if (!mod.empty())
            		instr = "at the end of the road, turn " + mod;
        		else
            		instr = "at the end of the road, turn";
    		}

    		// ---- ROUNDABOUT ----
    		else if (type == "roundabout")
			{
        		instr = "enter the roundabout and take the ";
        		instr += num_to_enum(exit_num) + " exit";
    		}

    		// ---- ROTARY ----
    		else if (type == "rotary")
			{
        		instr = "enter the rotary and take the ";
        		instr += num_to_enum(exit_num) + " exit";
    		}

    		// ---- EXIT ROUNDABOUT ----
    		else if (type == "exit roundabout")
			{
        		instr = "exit the roundabout";
    		}

    		// ---- EXIT ROTARY ----
    		else if (type == "exit rotary")
			{
        		instr = "exit the rotary";
    		}

    		// ---- ROUNDABOUT TURN ----
    		else if (type == "roundabout turn")
			{
        		instr = "at the roundabout, turn " + mod;
    		}

    		// ---- NOTIFICATION ----
    		else if (type == "notification")
			{
        		instr = DEFAULT_INSTR;
    		}

    		// unknown
    		else
			{
        		if (!mod.empty())
            		instr = "turn " + mod;
        		else
            		instr = DEFAULT_INSTR;
    		}

    		return instr;
		}

		static double dist(const msg::MapWaypoint& a, const msg::MapWaypoint& b)
		{
			double dx = b.pos.x - a.pos.x;
			double dy = b.pos.y - a.pos.y;
			double dz = b.pos.z - a.pos.z;
			return std::sqrt(dx * dx + dy * dy + dz * dz);
		}

		void RoutingComponent::serve()
		{
			double start_lat = _dest_lat;
			double start_lon = _dest_lon;

			{
				std::lock_guard<std::mutex> lock(_mtx);
				_ref_lat = _loc.ref_lat;
				_ref_lon = _loc.ref_lon;
				auto coord = geodesy::get_coord(_loc.pose.position.x, _loc.pose.position.y, _ref_lat, _ref_lon);
				start_lat = coord.lat() * 180.0 / M_PI;
				start_lon = coord.lon() * 180.0 / M_PI;
			}

			std::string url = "http://localhost:" + std::to_string(_osrm_port) + "/route/v1/driving/"
							  + std::to_string(start_lon) + "," + std::to_string(start_lat) + ";"
							  + std::to_string(_dest_lon) + "," + std::to_string(_dest_lat) + "?steps=true&overview=false";
			//RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "%s", url.c_str());

			std::string response;
			CURL* curl = curl_easy_init();
			curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
			curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_callback);
			curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
			curl_easy_perform(curl);
			curl_easy_cleanup(curl);
			//response += "\n\n";
			//RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "%s", response.c_str());

			// parse and check JSON
			auto osrm_routes = nlohmann::json::parse(response, nullptr, false);
			if (osrm_routes.is_discarded())
			{
				return;
			}
			auto routes_it = osrm_routes.find("routes");
			if (routes_it == osrm_routes.end() || !routes_it->is_array() || routes_it->empty())
			{
    			return;
			}
			auto& route_0 = (*routes_it)[0];
			if (!route_0.is_object())
			{
    			return;
			}
			auto legs_it = route_0.find("legs");
			if (legs_it == route_0.end() || !legs_it->is_array())
			{
    			return;
			}

			// build route and update marker
			msg::Path route;
			_route_marker.header.stamp = this->get_clock()->now();
			_route_marker.points.clear();
			for (const auto& leg : *legs_it)
			{
				auto steps_it = leg.find("steps");
				if (steps_it == leg.end() || !steps_it->is_array())
				{
    				continue;
				}

    			for (const auto& step : *steps_it)
				{
					// compute leg speed
					double avg_speed = 0.0;
					if (step.contains("duration") && step.contains("distance"))
					{
						double duration = 0.0;
						double distance = 0.0;

						if (step["duration"].is_number_float() || step["duration"].is_number_unsigned())
						{
							duration = step["duration"];
						}

						if (step["distance"].is_number_float() || step["distance"].is_number_unsigned())
						{
							distance = step["distance"];
						}

						if (duration > 0.0)
						{
							avg_speed = distance / duration;
						}
					}

					// add maneuver waypoint
					if (step.contains("maneuver"))
        			{
						// check location
						auto location_it = step["maneuver"].find("location");
						if (location_it == step["maneuver"].end()
							|| !location_it->is_array() || (location_it->size() < 2))
						{
							continue;
						}
						if (!(*location_it)[0].is_number() || !(*location_it)[1].is_number())
						{
							continue;
						}

						// compute position
						double lon = (*location_it)[0].get<double>();
						double lat = (*location_it)[1].get<double>();
						auto pos = geodesy::get_pos(lat * M_PI / 180.0,
													lon * M_PI / 180.0,
													_ref_lat, _ref_lon);

						std::string modifier = "";
						if (step["maneuver"].contains("modifier") && step["maneuver"]["modifier"].is_string())
						{
							modifier = step["maneuver"]["modifier"];
						}

						std::string type = DEFAULT_INSTR;
						if (step["maneuver"].contains("type") && step["maneuver"]["type"].is_string())
						{
							type = step["maneuver"]["type"];
						}

						int exit = 1;
						if (step["maneuver"].contains("exit") && step["maneuver"]["exit"].is_number_unsigned())
						{
							exit = step["maneuver"]["exit"];
						}

						// waypoint
						msg::MapWaypoint m_waypoint;
						m_waypoint.pos.x = pos.x();
						m_waypoint.pos.y = pos.y();
						m_waypoint.pos.z = 0.0;
						m_waypoint.vel = avg_speed;
						m_waypoint.tfl = false;
						m_waypoint.tfl_right = false;
						m_waypoint.instr.data = maneuver_to_instruction(type, modifier, exit);
						route.waypoints.push_back(m_waypoint);

						// waypoint marker
						geometry_msgs::msg::Point point;
						point.x = pos.x();
						point.y = pos.y();
						_route_marker.points.push_back(point);
					}

					// add polyline waypoints
					if (step.contains("geometry") && step["geometry"].is_string())
        			{
            			std::string encoded = step["geometry"];
            			auto poly_points = decode_polyline(encoded);

            			for (auto& p : poly_points)
            			{
                			auto ppos = geodesy::get_pos(p.first * M_PI / 180.0,
														 p.second * M_PI / 180.0,
														 _ref_lat, _ref_lon);

							// waypoint
							msg::MapWaypoint m_waypoint;
							m_waypoint.pos.x = ppos.x();
							m_waypoint.pos.y = ppos.y();
							m_waypoint.pos.z = 0.0;
							m_waypoint.vel = avg_speed;
							m_waypoint.tfl = false;
							m_waypoint.tfl_right = false;
							m_waypoint.instr.data = DEFAULT_INSTR;
							route.waypoints.push_back(m_waypoint);

							// waypoint marker
                			geometry_msgs::msg::Point geo_pt;
                			geo_pt.x = ppos.x();
                			geo_pt.y = ppos.y();
                			_route_marker.points.push_back(geo_pt);
            			}
        			}
    			}
			}

			const double MAX_WAYPOINT_DIST = 5.0;
			const double MAX_PREVIEW_DIST = 50.0;
			const double MAX_POST_DIST = 10.0;

			// interpolate waypoints
			std::vector<msg::MapWaypoint> waypoints;
			for (size_t i = 0; i + 1 < route.waypoints.size(); i++)
			{
    			const msg::MapWaypoint& w_c = route.waypoints[i];
    			const msg::MapWaypoint& w_n = route.waypoints[i + 1];

    			double w_dist = dist(w_c, w_n);

				waypoints.push_back(w_c);

    			if (w_dist > MAX_WAYPOINT_DIST)
    			{
        			int num_segments = static_cast<int>(std::ceil(w_dist / MAX_WAYPOINT_DIST));

					msg::MapWaypoint waypoint = w_c;
        			for (size_t j = 1; j < num_segments; j++)
        			{
            			double t = static_cast<double>(j) / num_segments;
            			waypoint.pos.x = w_c.pos.x + t * (w_n.pos.x - w_c.pos.x);
            			waypoint.pos.y = w_c.pos.y + t * (w_n.pos.y - w_c.pos.y);
						waypoint.pos.z = w_c.pos.z + t * (w_n.pos.z - w_c.pos.z);

            			waypoints.push_back(waypoint);
        			}
    			}
			}

			// push last waypoint
			if (!route.waypoints.empty())
			{
    			waypoints.push_back(route.waypoints.back());
			}
			// update route waypoints
			route.waypoints = std::move(waypoints);

			// compute waypoint yaws
    		for (size_t i = 0; i + 1 < route.waypoints.size(); i++)
			{
        		double dx = route.waypoints[i + 1].pos.x - route.waypoints[i].pos.x;
        		double dy = route.waypoints[i + 1].pos.y - route.waypoints[i].pos.y;
        		route.waypoints[i].yaw = std::atan2(dy, dx);
    		}
    		if (route.waypoints.size() > 1)
			{
        		route.waypoints.back().yaw = route.waypoints[route.waypoints.size() - 2].yaw;
    		}

			// add preview and post instructions
			std::string post_instr = "";
			double post_remaining = 0.0;
			for (size_t i = 0; i < route.waypoints.size(); i++)
			{
    			std::string& instr = route.waypoints[i].instr.data;

    			// distance to next point
    			double step_dist = 0.0;
    			if (i + 1 < route.waypoints.size())
				{
					step_dist = dist(route.waypoints[i], route.waypoints[i + 1]);
				}

    			// if inside post-maneuver window -> current instruction
    			if (post_remaining > 0.0)
    			{
        			instr = post_instr;
        			post_remaining -= step_dist;
        			continue;
    			}

    			// if this waypoint is a real maneuver -> start post window
    			if (instr != DEFAULT_INSTR)
    			{
        			post_instr = instr;
        			post_remaining = MAX_POST_DIST - step_dist;
        			continue;
    			}

    			// look ahead for next maneuver preview
    			double preview_dist = 0.0;
    			for (size_t j = i; j + 1 < route.waypoints.size(); j++)
    			{
					double d = dist(route.waypoints[j], route.waypoints[j + 1]);
        			preview_dist += d;

        			const std::string& next_instr = route.waypoints[j + 1].instr.data;
        			if (next_instr != DEFAULT_INSTR)
        			{
            			if (preview_dist <= MAX_PREVIEW_DIST)
            			{
							// round preview distance to multiples of 5
                			int d_rounded = std::max(5, static_cast<int>(std::round(preview_dist / 5.0) * 5.0));
                			instr = next_instr + " in " + std::to_string(d_rounded) + "m";
            			}
            			break;
        			}

        			if (preview_dist > MAX_PREVIEW_DIST)
					{
						break;
					}
    			}
			}

    		// for (size_t i = 0; i + 1 < route.waypoints.size(); i++)
			// {
			// 	std::cout << route.waypoints[i].instr.data << std::endl;
    		// }

			// header
			route.header.stamp = this->get_clock()->now();
			route.header.frame_id = "map";

			_pub_route->publish(route);
			_pub_route_marker->publish(_route_marker);
		}

		void RoutingComponent::on_localization(const msg::Localization &loc)
		{
			std::lock_guard<std::mutex> lock(_mtx);
			_loc = loc;
		}

	} // namespace map
} // namespace robocar