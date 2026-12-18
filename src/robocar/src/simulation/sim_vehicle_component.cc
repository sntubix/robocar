/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/simulation/sim_vehicle_component.h"
#include "robocar/core/geodesy.h"

#include <tf2/LinearMath/Quaternion.hpp>

namespace robocar
{
	namespace simulation
	{

		SimVehicleComponent::SimVehicleComponent(const std::string& name) : robocar::Component(name)
		{
			// params
			this->declare_parameter("ref_lat", 49.629727);
			this->declare_parameter("ref_lon", 6.157786);
			this->declare_parameter("gravity", 9.81);
			this->declare_parameter("wheel_base", 2.57);
			this->declare_parameter("rolling_resistance", 0.02);
			this->declare_parameter("drag", 0.00029);
			this->declare_parameter("max_steering", 0.57);
			this->declare_parameter("max_steering_speed", 0.356);
			this->declare_parameter("steering_kp", 0.8);
			this->declare_parameter("min_accel", -9.2);
			this->declare_parameter("max_accel", 2.52);
			this->declare_parameter("init_x", 0.0);
			this->declare_parameter("init_y", 0.0);
			this->declare_parameter("init_yaw", 0.2);

			_delta = this->get_parameter("period").as_int() / 1000.0;
			if (_delta <= 0.0)
			{
				throw std::invalid_argument("'period' must be > 0");
			}
			auto ref_lat = this->get_parameter("ref_lat").as_double();
			if ((ref_lat < -90.0) || (ref_lat > 90.0))
			{
				throw std::invalid_argument("'ref_lat' must belong to [-90.0, 90.0]");
			}
			auto ref_lon = this->get_parameter("ref_lon").as_double();
			if ((ref_lon < -180.0) || (ref_lon > 180.0))
			{
				throw std::invalid_argument("'ref_lon' must belong to [-180.0, 180.0]");
			}
			_gravity = this->get_parameter("gravity").as_double();
			if (_gravity <= 0.0)
			{
				throw std::invalid_argument("'gravity' must be > 0.0");
			}
			_wheel_base = this->get_parameter("wheel_base").as_double();
			if (_wheel_base <= 0.0)
			{
				throw std::invalid_argument("'wheel_base' must be > 0.0");
			}
			_rolling_resistance = this->get_parameter("rolling_resistance").as_double();
			if (_rolling_resistance <= 0.0)
			{
				throw std::invalid_argument("'rolling_resistance' must be > 0.0");
			}
			_drag = this->get_parameter("drag").as_double();
			if (_drag <= 0.0)
			{
				throw std::invalid_argument("'drag' must be > 0.0");
			}
			_max_steering = this->get_parameter("max_steering").as_double();
			if (_max_steering <= 0.0)
			{
				throw std::invalid_argument("'max_steering' must be > 0.0");
			}
			_max_steering_speed = this->get_parameter("max_steering_speed").as_double();
			if (_max_steering_speed <= 0.0)
			{
				throw std::invalid_argument("'max_steering_speed' must be > 0.0");
			}
			_steering_kp = this->get_parameter("steering_kp").as_double();
			if (_steering_kp <= 0.0)
			{
				throw std::invalid_argument("'steering_kp' must be > 0.0");
			}
			_min_accel = this->get_parameter("min_accel").as_double();
			if (_min_accel >= 0.0)
			{
				throw std::invalid_argument("'min_accel' must be < 0.0");
			}
			_max_accel = this->get_parameter("max_accel").as_double();
			if (_max_accel <= 0.0)
			{
				throw std::invalid_argument("'max_accel' must be > 0.0");
			}
			_x_init = this->get_parameter("init_x").as_double();
			_y_init = this->get_parameter("init_y").as_double();
			_yaw_init = this->get_parameter("init_yaw").as_double();

			auto now = this->get_clock()->now();
			auto now_stamp = robocar::utils::ros_to_unix_ms_time(now);

			// init actuator status
			_act_status.header.stamp = now;
			_act_status.ad_engaged = false;
			_act_status.steering_status_stamp = now_stamp;
			_act_status.steering_status = STATUS_DISABLED;
			_act_status.steering_stamp = now_stamp;
			_act_status.steering = 0.0;
			_act_status.throttle_status_stamp = now_stamp;
			_act_status.throttle_status = STATUS_DISABLED;
			_act_status.velocity_stamp = now_stamp;
			_act_status.velocity = 0.0;
			_act_status.brake_status_stamp = now_stamp;
			_act_status.brake_status = STATUS_DISABLED;
			_act_status.brake_stamp = now_stamp;
			_act_status.brake = 0.0;

			// init position
			_x = _x_init;
			_y = _y_init;
			_yaw = _yaw_init;
			_v = 0.0;
			_accel = 0.0;
			_loc.header.stamp = now;
			_loc.header.frame_id = "map";
			_loc.ref_lat = ref_lat * M_PI / 180.0;
			_loc.ref_lon = ref_lon * M_PI / 180.0;
			_loc.pose.position.x = _x;
			_loc.pose.position.y = _y;
			_loc.pose.position.z = 0.0;
			auto quaternion = tf2::Quaternion(0.0, 0.0, _yaw);
			_loc.pose.orientation.x = quaternion.x();
			_loc.pose.orientation.y = quaternion.y();
			_loc.pose.orientation.z = quaternion.z();
			_loc.pose.orientation.w = quaternion.w();
			_loc.roll = 0.0;
			_loc.pitch = 0.0;
			_loc.yaw = _yaw;
			_loc.vel = _v;
			_loc.accel = _accel;
			_loc.pos_rms = 0.0;

			// transform
			_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

			// publishers
			_pub_act_status = this->create_publisher<msg::ActStatus>("actuator/status", 1);
			_pub_gnss = this->create_publisher<msg::GNSS>("sensors/gnss", 1);
			_pub_perception_status = this->create_publisher<std_msgs::msg::Int32>("robocar_perception_component/status", 1);

			// subscribers
			_sub_act_toggle = this->create_subscription<msg::ActToggle>("actuator/toggle", 1,
																		std::bind(&SimVehicleComponent::on_act_toggle,
																				  this, std::placeholders::_1));
			_sub_act_cmd = this->create_subscription<msg::ActCmd>("actuator/command", 1,
																  std::bind(&SimVehicleComponent::on_act_cmd,
																			this, std::placeholders::_1));
		}

		void SimVehicleComponent::serve()
		{
			std::unique_lock<std::mutex> lock(_mtx);

			if (_act_status.ad_engaged)
			{
				_accel = 0.0;

				// rolling resistance
				_accel -= _rolling_resistance * _gravity;

				// drag
				_accel -= _drag * (_v * _v);

				// throttle and brake
				if (_act_cmd.throttle > 0.0)
				{
					_accel += _act_cmd.throttle * _max_accel;
				}
				if (_act_cmd.brake > 0.0)
				{
					_accel += _act_cmd.brake * _min_accel;
				}

				// engine braking
				if ((_act_cmd.throttle == 0.0) && (_act_cmd.brake == 0.0))
				{
					_accel += 0.1 * _min_accel;
				}

				// update speed
				_v += _accel * _delta;
				if (_v < 0.0)
				{
					_v = 0.0;
				}

				// update steering
				double steering_e = _act_cmd.steering - _steering;
				double steering_speed = std::min(std::abs(steering_e) * _steering_kp,
												 _max_steering_speed);
				if (steering_e > 0.0)
				{
					_steering += steering_speed * _delta;
				}
				else
				{
					_steering -= steering_speed * _delta;
				}
				if (_steering > _max_steering)
				{
					_steering = _max_steering;
				}
				if (_steering < -_max_steering)
				{
					_steering = -_max_steering;
				}

				// update position
				_yaw += std::tan(_steering) * _v * _delta / _wheel_base;
				_x += std::cos(_yaw) * _v * _delta;
				_y += std::sin(_yaw) * _v * _delta;
			}

			auto now = this->get_clock()->now();
			auto now_stamp = robocar::utils::ros_to_unix_ms_time(now);

			// publish actuator status
			_act_status.header.stamp = now;
			_act_status.steering_status_stamp = now_stamp;
			_act_status.throttle_status_stamp = now_stamp;
			_act_status.brake_status_stamp = now_stamp;
			_act_status.steering_stamp = now_stamp;
			_act_status.velocity_stamp = now_stamp;
			_act_status.brake_stamp = now_stamp;
			_act_status.steering = _steering;
			_act_status.velocity = _v;
			_act_status.brake = _act_cmd.brake;
			_pub_act_status->publish(_act_status);

			// update localization
			_loc.header.stamp = now;
			_loc.pose.position.x = _x;
			_loc.pose.position.y = _y;
			_loc.pose.position.z = 0;
			auto quaternion = tf2::Quaternion(0.0, 0.0, _yaw);
			_loc.pose.orientation.x = quaternion.x();
			_loc.pose.orientation.y = quaternion.y();
			_loc.pose.orientation.z = quaternion.z();
			_loc.pose.orientation.w = quaternion.w();
			_loc.yaw = _yaw;
			_loc.vel = _v;
			_loc.accel = _accel;

			// publish virtual GNSS
			msg::GNSS gnss;
			gnss.header.stamp = now;
			gnss.header.frame_id = "vehicle";
			gnss.imu_status = msg::GNSS::IMU_STATUS_FULL_NAV;
			gnss.fix_quality = msg::GNSS::FIX_QUALITY_RTK_FIXED;

			auto coord = robocar::geodesy::get_coord(_loc.pose.position.x, _loc.pose.position.y, _loc.ref_lat, _loc.ref_lon);
			gnss.lat = coord.lat() * 180.0 / M_PI;
			gnss.lon = coord.lon() * 180.0 / M_PI;
			//gnss.altitude = 0.0;
			//gnss.roll = 0.0;
			//gnss.pitch = 0.0;

			auto gnss_heading = -_loc.yaw + M_PI_2;
			if (gnss_heading >= 2 * M_PI)
			{
				gnss_heading -= (2 * M_PI);
			}
			if (gnss_heading < 0.0)
			{
				gnss_heading += (2 * M_PI);
			}
			gnss.heading = gnss_heading * 180.0 / M_PI;

			//gnss.velocity_north = 0.0;
			//gnss.velocity_east = 0.0;
			//gnss.velocity_down = 0.0;
			gnss.velocity = _loc.vel;
			//gnss.angular_rate_x = 0.0;
			//gnss.angular_rate_y = 0.0;
			//gnss.angular_rate_z = 0.0;
			gnss.accel_x = _loc.accel;
			//gnss.accel_y = 0.0;
			//gnss.accel_z = 0.0;
			gnss.pos_rms = 0.0;
			//gnss.sigma_x = 0.0;
			//gnss.sigma_y = 0.0;
			//gnss.sigma_z = 0.0;
			_pub_gnss->publish(gnss);

			// publish transform
			geometry_msgs::msg::TransformStamped tf_stamped;
			tf_stamped.header.stamp = _loc.header.stamp;
			tf_stamped.header.frame_id = "map";
			tf_stamped.child_frame_id = "vehicle";
			tf_stamped.transform.translation.x = _loc.pose.position.x;
			tf_stamped.transform.translation.y = _loc.pose.position.y;
			tf_stamped.transform.translation.z = _loc.pose.position.z;
			tf_stamped.transform.rotation.x = quaternion.x();
			tf_stamped.transform.rotation.y = quaternion.y();
			tf_stamped.transform.rotation.z = quaternion.z();
			tf_stamped.transform.rotation.w = quaternion.w();
			_tf_broadcaster->sendTransform(tf_stamped);

			// publish virtual perception status
			std_msgs::msg::Int32 perception_status;
			perception_status.data = STATUS_OK;
			_pub_perception_status->publish(perception_status);
		}

		void SimVehicleComponent::on_act_toggle(const msg::ActToggle &act_toggle)
		{
			std::lock_guard<std::mutex> lock(_mtx);
			if ((!_act_status.ad_engaged) && (act_toggle.toggle))
			{
				_x = _x_init;
				_y = _y_init;
				_yaw = _yaw_init;
				_act_status.ad_engaged = true;
				_act_status.steering_status = STATUS_ENABLED;
				_act_status.throttle_status = STATUS_ENABLED;
				_act_status.brake_status = STATUS_ENABLED;
			}
			if (!act_toggle.toggle)
			{
				_v = 0.0;
				_accel = 0.0;
				_act_status.ad_engaged = false;
				_act_status.steering_status = STATUS_DISABLED;
				_act_status.throttle_status = STATUS_DISABLED;
				_act_status.brake_status = STATUS_DISABLED;
			}
		}

		void SimVehicleComponent::on_act_cmd(const msg::ActCmd &act_cmd)
		{
			std::lock_guard<std::mutex> lock(_mtx);
			_act_cmd = act_cmd;
		}

	} // namespace simulation
} // namespace robocar