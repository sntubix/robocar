/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/control/control_component.h"

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

namespace robocar
{
	namespace control
	{

		ControlComponent::ControlComponent(const std::string& name) : robocar::Component(name)
		{
			// params
			this->declare_parameter("wheel_base", 2.57);
			this->declare_parameter("minimum_distance", 6.5);
			this->declare_parameter("target_time", 1.5);
			this->declare_parameter("curvature_theta", 0.14);
			this->declare_parameter("steering_kp", 0.7);
			this->declare_parameter("max_steering_kp", 5.4);
			this->declare_parameter("max_steering", 0.57);
			this->declare_parameter("slope_factor", 3.7);
			this->declare_parameter("velocity_kp_a", 0.4);
			this->declare_parameter("velocity_kp_b", 0.29);
			this->declare_parameter("velocity_ki_a", 0.002);
			this->declare_parameter("velocity_ki_b", 0.011);
			this->declare_parameter("velocity_ki_window", 40);
			this->declare_parameter("velocity_kd_a", 0.02);
			this->declare_parameter("velocity_kd_b", 0.04);
			this->declare_parameter("rss_min_dist", 8.0);
            this->declare_parameter("rss_reaction_time", 0.3);
            this->declare_parameter("rss_max_accel", 2.5);
            this->declare_parameter("rss_min_brake", 1.5);
            this->declare_parameter("rss_max_brake", 9.0);
			this->declare_parameter("safe_dist_kp", 0.14);
			this->declare_parameter("safe_dist_ki", 0.004);
			this->declare_parameter("safe_dist_ki_window", 40);
			this->declare_parameter("safe_dist_kd", 0.02);
			this->declare_parameter("smooth_brake", 0.32);
			this->declare_parameter("smooth_brake_min_dist", 12.0);
			this->declare_parameter("smooth_brake_duration", 2000);
			this->declare_parameter("th_filter_coef", 0.9);
			this->declare_parameter("th_filter_duration", 700);
			this->declare_parameter("stop_velocity", 2.0);
			this->declare_parameter("max_throttle", 0.6);
			this->declare_parameter("max_brake", 0.5);

			_wheel_base = this->get_parameter("wheel_base").as_double();
			if (_wheel_base <= 0.0)
			{
				throw std::invalid_argument("'wheel_base' must be > 0.0");
			}
			_minimum_distance = this->get_parameter("minimum_distance").as_double();
			if (_minimum_distance <= 0.0)
			{
				throw std::invalid_argument("'minimum_distance' must be > 0.0");
			}
			_target_time = this->get_parameter("target_time").as_double();
			if (_target_time <= 0.0)
			{
				throw std::invalid_argument("'target_time' must be > 0.0");
			}
			_curv_theta = this->get_parameter("curvature_theta").as_double();
			if (_curv_theta <= 0.0)
			{
				throw std::invalid_argument("'curvature_theta' must be > 0.0");
			}
			_steering_kp = this->get_parameter("steering_kp").as_double();
			if (_steering_kp <= 0.0)
			{
				throw std::invalid_argument("'steering_kp' must be > 0.0");
			}
			_max_steering_kp = this->get_parameter("max_steering_kp").as_double();
			if (_max_steering_kp <= 0.0)
			{
				throw std::invalid_argument("'max_steering_kp' must be > 0.0");
			}
			_max_steering = this->get_parameter("max_steering").as_double();
			if (_max_steering <= 0.0)
			{
				throw std::invalid_argument("'max_steering' must be > 0.0");
			}
			_velocity_kp_a = this->get_parameter("velocity_kp_a").as_double();
			if (_velocity_kp_a <= 0.0)
			{
				throw std::invalid_argument("'velocity_kp_a' must be > 0.0");
			}
			_slope_factor = this->get_parameter("slope_factor").as_double();
			if (_slope_factor <= 0.0)
			{
				throw std::invalid_argument("'slope_factor' must be > 0.0");
			}
			_velocity_kp_b = this->get_parameter("velocity_kp_b").as_double();
			if (_velocity_kp_b <= 0.0)
			{
				throw std::invalid_argument("'velocity_kp_b' must be > 0.0");
			}
			_velocity_ki_a = this->get_parameter("velocity_ki_a").as_double();
			if (_velocity_ki_a <= 0.0)
			{
				throw std::invalid_argument("'velocity_ki_a' must be > 0.0");
			}
			_velocity_ki_b = this->get_parameter("velocity_ki_b").as_double();
			if (_velocity_ki_b <= 0.0)
			{
				throw std::invalid_argument("'velocity_ki_b' must be > 0.0");
			}
			_velocity_ki_window = this->get_parameter("velocity_ki_window").as_int();
			if (_velocity_ki_window <= 0)
			{
				throw std::invalid_argument("'velocity_ki_window' must be > 0");
			}
			for (int i = 0; i < _velocity_ki_window; i++)
			{
				_prev_velocity_e.push_back(0.0);
			}
			_velocity_kd_a = this->get_parameter("velocity_kd_a").as_double();
			if (_velocity_kd_a <= 0.0)
			{
				throw std::invalid_argument("'velocity_kd_a' must be > 0.0");
			}
			_velocity_kd_b = this->get_parameter("velocity_kd_b").as_double();
			if (_velocity_kd_b <= 0.0)
			{
				throw std::invalid_argument("'velocity_kd_b' must be > 0.0");
			}
			_rss_min_dist = this->get_parameter("rss_min_dist").as_double();
			if (_rss_min_dist <= 0.0)
			{
				throw std::invalid_argument("'rss_min_dist' must be > 0.0");
			}
			_rss_reaction_time = this->get_parameter("rss_reaction_time").as_double();
			if (_rss_reaction_time <= 0.0)
			{
				throw std::invalid_argument("'rss_reaction_time' must be > 0.0");
			}
			_rss_max_accel = this->get_parameter("rss_max_accel").as_double();
			if (_rss_max_accel <= 0.0)
			{
				throw std::invalid_argument("'rss_max_accel' must be > 0.0");
			}
			_rss_min_brake = this->get_parameter("rss_min_brake").as_double();
			if (_rss_min_brake <= 0.0)
			{
				throw std::invalid_argument("'rss_min_brake' must be > 0.0");
			}
			_rss_max_brake = this->get_parameter("rss_max_brake").as_double();
			if (_rss_max_brake <= 0.0)
			{
				throw std::invalid_argument("'rss_max_brake' must be > 0.0");
			}
			_safe_dist_kp = this->get_parameter("safe_dist_kp").as_double();
			if (_safe_dist_kp <= 0.0)
			{
				throw std::invalid_argument("'safe_dist_kp' must be > 0.0");
			}
			_safe_dist_ki = this->get_parameter("safe_dist_ki").as_double();
			if (_safe_dist_ki <= 0.0)
			{
				throw std::invalid_argument("'safe_dist_ki' must be > 0.0");
			}
			_safe_dist_ki_window = this->get_parameter("safe_dist_ki_window").as_int();
			if (_safe_dist_ki_window <= 0)
			{
				throw std::invalid_argument("'safe_dist_ki_window' must be > 0");
			}
			for (int i = 0; i < _safe_dist_ki_window; i++)
			{
				_prev_safe_dist_e.push_back(0.0);
			}
			_safe_dist_kd = this->get_parameter("safe_dist_kd").as_double();
			if (_safe_dist_kd <= 0.0)
			{
				throw std::invalid_argument("'safe_dist_kd' must be > 0.0");
			}
			_smooth_brake = this->get_parameter("smooth_brake").as_double();
			if (_smooth_brake <= 0.0)
			{
				throw std::invalid_argument("'smooth_brake' must be > 0.0");
			}
			_smooth_brake_min_dist = this->get_parameter("smooth_brake_min_dist").as_double();
			if (_smooth_brake_min_dist <= 0.0)
			{
				throw std::invalid_argument("'smooth_brake_min_dist' must be > 0.0");
			}
			_smooth_brake_duration = this->get_parameter("smooth_brake_duration").as_int();
			if (_smooth_brake_duration <= 0)
			{
				throw std::invalid_argument("'smooth_brake_duration' must be > 0");
			}
			_th_filter_coef = this->get_parameter("th_filter_coef").as_double();
			if ((_th_filter_coef <= 0.0) || (_th_filter_coef >= 1.0))
			{
				throw std::invalid_argument("'th_filter_coef' must belong to ]0.0, 1.0[");
			}
			_th_filter_duration = this->get_parameter("th_filter_duration").as_int();
			if (_th_filter_duration <= 0)
			{
				throw std::invalid_argument("'th_filter_duration' must be > 0");
			}
			_stop_velocity = this->get_parameter("stop_velocity").as_double();
			if (_stop_velocity <= 0.0)
			{
				throw std::invalid_argument("'stop_velocity' must be > 0.0");
			}
			_max_throttle = this->get_parameter("max_throttle").as_double();
			if ((_max_throttle <= 0.0) || (_max_throttle > 1.0))
			{
				throw std::invalid_argument("'max_throttle' must belong to ]0.0, 1.0]");
			}
			_max_brake = this->get_parameter("max_brake").as_double();
			if ((_max_brake <= 0.0) || (_max_brake > 1.0))
			{
				throw std::invalid_argument("'max_brake' must belong to ]0.0, 1.0]");
			}

			// init target marker
			_target_marker.id = 2;
			_target_marker.header.stamp = this->get_clock()->now();
			_target_marker.header.frame_id = "vehicle";
			_target_marker.action = visualization_msgs::msg::Marker::ADD;
			_target_marker.type = visualization_msgs::msg::Marker::POINTS;
			_target_marker.pose.orientation.w = 1.0;
			_target_marker.scale.x = 0.5;
			_target_marker.scale.y = 0.5;
			_target_marker.color.a = 0.5f;
			_target_marker.color.r = 0.8f;
			_target_marker.color.g = 0.0f;
			_target_marker.color.b = 0.2f;

			// publishers
			_pub_act = this->create_publisher<msg::ActCmd>("control/command", 1);
			_pub_log = this->create_publisher<msg::Logging>("control/logging", 1);
			_pub_target_marker = this->create_publisher<visualization_msgs::msg::Marker>("viz/control/target", 1);
			// subscribers
			_sub_loc = this->create_subscription<msg::Localization>("localization/localization", 1,
																	std::bind(&ControlComponent::on_localization,
																			  this, std::placeholders::_1));
			_sub_planning = this->create_subscription<msg::Planning>("planning/trajectory", 1,
																	 std::bind(&ControlComponent::on_planning,
																			   this, std::placeholders::_1));
			_sub_status = this->create_subscription<msg::Vehicle>("vehicle/status", 1,
																  std::bind(&ControlComponent::on_vehicle,
																			this, std::placeholders::_1));
		}

		void ControlComponent::serve()
		{
			bool ad_engaged = false;
			double curr_steering = 0.0;
			msg::Localization loc;
			msg::Planning planning;

			// retrieve latest control data
			{
				auto lock = std::lock_guard<std::mutex>(_mtx);
				ad_engaged = _ad_engaged;
				curr_steering = _vehicle_steering;
				loc = _loc;
				planning = _planning;
			}

			// timestamp
			auto loc_stamp = loc.header.stamp;
			uint64_t stamp = robocar::utils::ros_to_unix_ms_time(loc.header.stamp);

			// velocities
			double curr_vel = loc.vel;
			double target_velocity = planning.target_velocity;
			double obstacle_d = planning.obstacle_d;
			double obstacle_dv = planning.obstacle_dv;

			// transform points into vehicle frame
			if ((planning.trajectory.points.size() > 0) && (planning.header.frame_id != "vehicle"))
			{
				planning.trajectory = transform(planning.trajectory, loc);
			}

			// dt
			double dt = (stamp - _prev_stamp) / 1000.0;
			_prev_stamp = stamp;

			// init actuation
			msg::ActCmd act;
			act.header.stamp = loc_stamp;
			act.mode = ACT_OVERRIDE_NONE;
			act.steering = 0.0;
			act.throttle = 0.0;
			act.brake = 0.0;

			// init target point
			nav_msgs::msg::TrajectoryPoint target_point;
			double target_point_vel = 0.0;
			double target_point_accel = 0.0;

			// other init
			double velocity_dt_e = 0.0;
			double safe_dist = 0.0;
			double safe_dist_e = 0.0;
			double safe_dist_dt_e = 0.0;

			// pure pursuit
			double pp_steering = 0.0;
			double throttle = 0.0;
			if (planning.trajectory.points.size() > 0)
			{
				// estimate waypoints curvature
				int nb = 0;
				double prev_theta = 0.0;
				double curvature = 0.0;
				double max_d = (_target_time * curr_vel);
				for (auto &waypoint : planning.trajectory.points)
				{
					double d = std::sqrt((waypoint.pose.position.x * waypoint.pose.position.x)
										 + (waypoint.pose.position.y * waypoint.pose.position.y));
					if (d > max_d)
					{
						break;
					}

					double waypoint_yaw = tf2::getYaw(waypoint.pose.orientation);
					if (waypoint_yaw != prev_theta)
					{
						double diff = waypoint_yaw - prev_theta;
						if (diff > M_PI)
						{
							diff -= (2 * M_PI);
						}
						if (diff < -M_PI)
						{
							diff += (2 * M_PI);
						}
						diff = std::abs(diff);
						curvature += diff;
						prev_theta = waypoint_yaw;
						nb++;
					}
				}
				if (nb != 0)
				{
					curvature = curvature / nb;
				}
				else
				{
					curvature = _curv_theta;
				}
				if (curvature > _curv_theta)
				{
					curvature = _curv_theta;
				}
				curvature = curvature / _curv_theta;
				curvature = ((1.0 - _curv_smoothing) * curvature) + (_curv_smoothing * _prev_curv);
				_prev_curv = curvature;

				// compute target point
				double dist = 0.0;
				double path_dist = 0.0;
				double prev_x = 0.0;
				double prev_y = 0.0;
				int max_index = 0;
				double max_dist = 0.0;
				double max_path_dist = 0.0;
				double target_distance = std::max(_target_time * curr_vel * (1.0 - curvature),
												  _minimum_distance);
				for (int i = 0; i < planning.trajectory.points.size(); i++)
				{
					// path distance
					double dx = planning.trajectory.points[i].pose.position.x - prev_x;
					double dy = planning.trajectory.points[i].pose.position.y - prev_y;
					path_dist += std::sqrt((dx * dx) + (dy * dy));
					prev_x = planning.trajectory.points[i].pose.position.x;
					prev_y = planning.trajectory.points[i].pose.position.y;
					// euclidean distance
					dist = std::sqrt((planning.trajectory.points[i].pose.position.x * planning.trajectory.points[i].pose.position.x)
									 + (planning.trajectory.points[i].pose.position.y * planning.trajectory.points[i].pose.position.y));

					// point closest to target distance
					if (dist >= target_distance)
					{
						target_point = planning.trajectory.points[i];
						target_distance = dist;
						break;
					}
					// farthest point
					if (dist > max_dist)
					{
						max_index = i;
						max_dist = dist;
						max_path_dist = path_dist;
					}
					// choose farthest point as target if none is found
					if (i == (planning.trajectory.points.size() - 1))
					{
						target_point = planning.trajectory.points[max_index];
						target_distance = max_dist;
						path_dist = max_path_dist;
					}
				}

				// compute target point velocity and acceleration
				target_point_vel = std::sqrt((target_point.velocity.linear.x * target_point.velocity.linear.x)
											 + (target_point.velocity.linear.y * target_point.velocity.linear.y));
				target_point_accel = std::sqrt((target_point.acceleration.linear.x * target_point.acceleration.linear.x)
											   + (target_point.acceleration.linear.y * target_point.acceleration.linear.y));

				// compute steering
				if (target_distance > 0.0)
				{
					// pure pursuit
					double alpha = atan2(target_point.pose.position.y, target_point.pose.position.x);
					pp_steering = atan2(2 * _wheel_base * sin(alpha), target_distance);
					// steering P
					double steering_e = (1.0 - curvature) * (pp_steering - curr_steering);
					double steering_kp = std::min(_steering_kp * curr_vel, _max_steering_kp);
					pp_steering += (steering_kp * steering_e);
				}
				if (pp_steering > _max_steering)
				{
					pp_steering = _max_steering;
				}
				if (pp_steering < -_max_steering)
				{
					pp_steering = -_max_steering;
				}

				// velocity P error
				target_velocity = std::min(target_velocity, target_point_vel);
				double velocity_e = (target_velocity - curr_vel);
				// velocity I error
				if (ad_engaged)
				{
					_prev_velocity_e.push_back(velocity_e);
					_velocity_sum_e += velocity_e;
					if (_prev_velocity_e.size() > _velocity_ki_window)
					{
						_velocity_sum_e -= _prev_velocity_e.front();
						_prev_velocity_e.pop_front();
					}
				}
				else
				{
					_velocity_sum_e = 0.0;
					_prev_velocity_e.clear();
				}
				// velocity D error
				velocity_dt_e = 0.0;
				if (dt > 0.0)
				{
					velocity_dt_e = (velocity_e - _p_velocity_e) / dt;
				}
				_p_velocity_e = velocity_e;

				// slope correction
				double slope_corr = 0.0;
				if (loc.pitch < 0.0)
				{
					slope_corr = -loc.pitch * _slope_factor;
				}

				// throttle PID
				if (target_point_accel > 0.0)
				{
					throttle = (1.0 + slope_corr) * ((_velocity_kp_a * target_point_accel) + (_velocity_ki_a * _velocity_sum_e)) + (_velocity_kd_a * velocity_dt_e);
				}
				else
				{
					throttle = (_velocity_kp_b * target_point_accel) + (_velocity_ki_b * _velocity_sum_e) + (_velocity_kd_b * velocity_dt_e);
				}

				// RSS safe distance
				double v_r = curr_vel;
				double v_f = curr_vel + obstacle_dv;
				if (v_f < 0.0)
				{
					v_r += std::abs(v_f);
					v_f = 0.0;
				}
				safe_dist = _rss_min_dist + (v_r * _rss_reaction_time) + (0.5 * _rss_max_accel * _rss_reaction_time * _rss_reaction_time) + (std::pow(v_r + _rss_reaction_time * _rss_max_accel, 2.0) / (2 * _rss_min_brake)) - ((v_f * v_f) / (2 * _rss_max_brake));
				if (safe_dist < 0.0)
				{
					safe_dist = 0.0;
				}

				// safe distance P error
				safe_dist_e = 0.0;
				if ((obstacle_d < safe_dist) && (obstacle_d != -1.0))
				{
					safe_dist_e = obstacle_d - safe_dist;
				}
				// safe distance I error
				_prev_safe_dist_e.push_back(safe_dist_e);
				_safe_dist_sum_e += safe_dist_e;
				if (_prev_safe_dist_e.size() > _safe_dist_ki_window)
				{
					_safe_dist_sum_e -= _prev_safe_dist_e.front();
					_prev_safe_dist_e.pop_front();
				}
				// safe distance D error
				safe_dist_dt_e = 0.0;
				if ((dt > 0.0) && (_p_obstacle_d != -1.0))
				{
					safe_dist_dt_e = (safe_dist_e - _p_safe_dist_e) / dt;
				}

				if (safe_dist_e < 0.0)
				{
					_velocity_sum_e = 0.0;
					_prev_velocity_e.clear();

					// safe distance PID
					// TODO rss decreases throttle instead of override ?
					throttle = (_safe_dist_kp * safe_dist_e) + (_safe_dist_ki * _safe_dist_sum_e) + (_safe_dist_kd * safe_dist_dt_e);

					// smooth braking
					if (_smooth_braking == 0)
					{
						_smooth_braking = 1;
						_smooth_braking_stamp = stamp;
						_safe_dist_sum_e = 0.0;
						_prev_safe_dist_e.clear();
					}
					if (_smooth_braking == 1)
					{
						if ((stamp - _smooth_braking_stamp) > _smooth_brake_duration)
						{
							_smooth_braking = 2;
							_safe_dist_sum_e = 0.0;
							_prev_safe_dist_e.clear();
						}

						if (safe_dist > _smooth_brake_min_dist)
						{
							throttle = std::max(-_smooth_brake, throttle);
						}
					}
				}
				else
				{
					_smooth_braking = 0;
				}

				// trigger throttle filter
				if (!_th_filter && (_p_safe_dist_e < 0.0) && (safe_dist_e >= 0.0))
				{
					_th_filter = true;
					_th_filter_stamp = stamp;
				}
				// check disable throttle filter
				if ((_th_filter && ((stamp - _th_filter_stamp) > _th_filter_duration)) || (safe_dist_e < 0.0))
				{
					_th_filter = false;
				}
				// apply throttle filter
				if (_th_filter)
				{
					throttle = _th_filter_coef * _prev_throttle + (1.0 - _th_filter_coef) * throttle;
				}
				_p_obstacle_d = obstacle_d;
				_p_safe_dist_e = safe_dist_e;
				_prev_throttle = throttle;

				// throttle and brake bounds
				if (throttle > _max_throttle)
				{
					throttle = _max_throttle;
				}
				if (throttle < -_max_brake)
				{
					throttle = -_max_brake;
				}
				if ((obstacle_d >= 0.0) && (obstacle_d < _rss_min_dist) && (curr_vel < _stop_velocity))
				{
					target_velocity = 0.0;
					throttle = -_smooth_brake;
				}

				// set actuation
				act.steering = pp_steering;
				if (throttle >= 0.0)
				{
					act.throttle = throttle;
					act.brake = 0.0;
				}
				else
				{
					act.throttle = 0.0;
					act.brake = -throttle;
				}
			}
			else
			{
				target_velocity = 0.0;
				act.steering = 0.0;
				act.throttle = 0.0;
				act.brake = 0.0;
			}

			// logs
			std_msgs::msg::String name;
			msg::Logging log;
			log.header.stamp = loc_stamp;
			log.header.frame_id = "vehicle";
			name.data = "steering";
			log.name.push_back(name);
			log.value.push_back(curr_steering);
			name.data = "steering_control";
			log.name.push_back(name);
			log.value.push_back(pp_steering);
			// name.data = "curvature";
			// log.name.push_back(name);
			// log.value.push_back(curvature);
			// name.data = "target_distance";
			// log.name.push_back(name);
			// log.value.push_back(target_distance);
			// name.data = "steering_e";
			// log.name.push_back(name);
			// log.value.push_back(steering_e);
			// name.data = "steering_kp";
			// log.name.push_back(name);
			// log.value.push_back(steering_kp);
			name.data = "velocity";
			log.name.push_back(name);
			log.value.push_back(curr_vel);
			name.data = "target_velocity";
			log.name.push_back(name);
			log.value.push_back(target_velocity);
			name.data = "target_accel";
			log.name.push_back(name);
			log.value.push_back(target_point_accel);
			name.data = "throttle_control";
			log.name.push_back(name);
			log.value.push_back(throttle);
			if (target_point_accel > 0.0)
			{
				name.data = "velocity_kp";
				log.name.push_back(name);
				log.value.push_back(_velocity_kp_a * target_point_accel);
				name.data = "velocity_ki";
				log.name.push_back(name);
				log.value.push_back(_velocity_ki_a * _velocity_sum_e);
				name.data = "velocity_kd";
				log.name.push_back(name);
				log.value.push_back(_velocity_kd_a * velocity_dt_e);
			}
			else
			{
				name.data = "velocity_kp";
				log.name.push_back(name);
				log.value.push_back(_velocity_kp_b * target_point_accel);
				name.data = "velocity_ki";
				log.name.push_back(name);
				log.value.push_back(_velocity_ki_b * _velocity_sum_e);
				name.data = "velocity_kd";
				log.name.push_back(name);
				log.value.push_back(_velocity_kd_b * velocity_dt_e);
			}
			name.data = "safe_dist";
			log.name.push_back(name);
			log.value.push_back(safe_dist);
			name.data = "safe_dist_kp";
			log.name.push_back(name);
			log.value.push_back(_safe_dist_kp * safe_dist_e);
			name.data = "safe_dist_ki";
			log.name.push_back(name);
			log.value.push_back(_safe_dist_ki * _safe_dist_sum_e);
			name.data = "safe_dist_kd";
			log.name.push_back(name);
			log.value.push_back(_safe_dist_kd * safe_dist_dt_e);
			name.data = "obstacle_d";
			log.name.push_back(name);
			log.value.push_back(obstacle_d);
			name.data = "obstacle_dv";
			log.name.push_back(name);
			log.value.push_back(obstacle_dv);

			// publish actuation and log
			_pub_act->publish(act);
			_pub_log->publish(log);

			// publish target marker
			_target_marker.points.clear();
			geometry_msgs::msg::Point point;
			point.x = target_point.pose.position.x;
			point.y = target_point.pose.position.y;
			point.z = target_point.pose.position.z;
			_target_marker.points.push_back(point);
			_pub_target_marker->publish(_target_marker);
		}

		nav_msgs::msg::Trajectory ControlComponent::transform(nav_msgs::msg::Trajectory const &t, msg::Localization const &loc)
		{
			nav_msgs::msg::Trajectory _t;
			_t.header.stamp = t.header.stamp;
			_t.header.frame_id = "vehicle";

			double cos_theta = std::cos(loc.yaw);
			double sin_theta = std::sin(loc.yaw);

			for (auto const &point : t.points)
			{
				// translation
				double dx = point.pose.position.x - loc.pose.position.x;
				double dy = point.pose.position.y - loc.pose.position.y;

				// rotation
				double x = cos_theta * dx + sin_theta * dy;
				if (x <= 0.0)
				{
					continue; // drop points behind the vehicle
				}
				double y = -sin_theta * dx + cos_theta * dy;

				// trajectory point
				nav_msgs::msg::TrajectoryPoint w = point;
				w.header.frame_id = "vehicle";
				w.pose.position.x = x;
				w.pose.position.y = y;
				w.pose.position.z = point.pose.position.z - loc.pose.position.z;
				auto q = tf2::Quaternion(0.0, 0.0, tf2::getYaw(point.pose.orientation) - loc.yaw);
				w.pose.orientation.x = q.x();
				w.pose.orientation.y = q.y();
				w.pose.orientation.z = q.z();
				w.pose.orientation.w = q.w();

				// velocity
				double vx = cos_theta * w.velocity.linear.x + sin_theta * w.velocity.linear.y;
				double vy = -sin_theta * w.velocity.linear.x + cos_theta * w.velocity.linear.y;
				w.velocity.linear.x = vx;
				w.velocity.linear.y = vy;

				// acceleration
				double ax = cos_theta * w.acceleration.linear.x + sin_theta * w.acceleration.linear.y;
				double ay = -sin_theta * w.acceleration.linear.x + cos_theta * w.acceleration.linear.y;
				w.acceleration.linear.x = ax;
				w.acceleration.linear.y = ay;

				_t.points.push_back(w);
			}
			return _t;
		}

		void ControlComponent::on_localization(const msg::Localization &loc)
		{
			auto lock = std::lock_guard<std::mutex>(_mtx);
			_loc = loc;
		}

		void ControlComponent::on_planning(const msg::Planning &planning)
		{
			auto lock = std::lock_guard<std::mutex>(_mtx);
			_planning = planning;
		}

		void ControlComponent::on_vehicle(const msg::Vehicle &vehicle)
		{
			auto lock = std::lock_guard<std::mutex>(_mtx);
			_ad_engaged = vehicle.ad_engaged;
			_vehicle_steering = vehicle.steering;
		}

	} // namespace control
} // namespace robocar