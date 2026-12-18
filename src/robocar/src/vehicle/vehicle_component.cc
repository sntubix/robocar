/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/vehicle/vehicle_component.h"

using namespace robocar::vehicle;

VehicleComponent::VehicleComponent(const std::string& name) : robocar::Component(name)
{
	// params
	this->declare_parameter("can_steering_timeout", 500);
	this->declare_parameter("can_speed_timeout", 500);
	this->declare_parameter("can_brake_timeout", 500);
	this->declare_parameter("input_timeout", 750);
	this->declare_parameter("act_smoothing", 0.33);
	this->declare_parameter("act_threshold", 0.01);
	this->declare_parameter("steering_safety_speed", 0.4);
	this->declare_parameter("steering_safety_window", 5);
	this->declare_parameter("steering_safety_coef", 0.021);

	_can_steering_timeout = std::max(static_cast<int>(this->get_parameter("can_steering_timeout").as_int()), 0);
	_can_speed_timeout = std::max(static_cast<int>(this->get_parameter("can_speed_timeout").as_int()), 0);
	_can_brake_timeout = std::max(static_cast<int>(this->get_parameter("can_brake_timeout").as_int()), 0);
	_input_timeout = std::max(static_cast<int>(this->get_parameter("input_timeout").as_int()), 0);
	_act_smoothing = this->get_parameter("act_smoothing").as_double();
	if ((_act_smoothing <= 0.0) || (_act_smoothing > 1.0))
	{
		throw std::invalid_argument("'act_smoothing' must belong to ]0.0, 1.0]");
	}
	_act_threshold = this->get_parameter("act_threshold").as_double();
	if ((_act_threshold <= 0.0) || (_act_threshold >= 1.0))
	{
		throw std::invalid_argument("'act_threshold' must belong to ]0.0, 1.0[");
	}
	_max_steering_speed = this->get_parameter("steering_safety_speed").as_double();
	if (_max_steering_speed <= 0.0)
	{
		throw std::invalid_argument("'steering_safety_speed' must be > 0.0");
	}
	int steering_safety_window = this->get_parameter("steering_safety_window").as_int();
	if (steering_safety_window <= 0)
	{
		throw std::invalid_argument("'steering_safety_window' must be > 0.0");
	}
	_steering_safety_coef = this->get_parameter("steering_safety_coef").as_double();
	if (_steering_safety_coef <= 0.0)
	{
		throw std::invalid_argument("'steering_safety_coef' must be > 0.0");
	}

	// init actuation
	auto now = this->get_clock()->now();
	auto now_unix = robocar::utils::ros_to_unix_ms_time(now);
	_act_status.header.stamp = now;
	_act_status.ad_engaged = false;
	_act_status.steering_status_stamp = now_unix;
	_act_status.throttle_status_stamp = now_unix;
	_act_status.brake_status_stamp = now_unix;
	_act_status.steering_status = STATUS_NONE;
	_act_status.throttle_status = STATUS_NONE;
	_act_status.brake_status = STATUS_NONE;
	_act_status.steering_stamp = now_unix;
	_act_status.velocity_stamp = now_unix;
	_act_status.brake_stamp = now_unix;
	_act_status.steering = 0.0;
	_act_status.velocity = 0.0;
	_act_status.brake = 0.0;
	_act_control.header.stamp = now;
	_act_control.mode = ACT_OVERRIDE_NONE;
	_act_control.steering = 0.0;
	_act_control.throttle = 0.0;
	_act_control.brake = 0.0;
	_act_input.header.stamp = now;
	_act_input.mode = ACT_OVERRIDE_NONE;
	_act_input.steering = 0.0;
	_act_input.throttle = 0.0;
	_act_input.brake = 0.0;

	// init steering safety
	_min_steering_speed = (0.2 * _max_steering_speed);
	_steering_delta.resize(steering_safety_window);
	for (int i = 0; i < _steering_delta.size(); i++)
	{
		_steering_delta[i] = 0.0;
	}

	// publishers
	_pub_vehicle = this->create_publisher<msg::Vehicle>("vehicle/status", 1);
	_pub_act_toggle = this->create_publisher<msg::ActToggle>("actuator/toggle", 1);
	_pub_act_cmd = this->create_publisher<msg::ActCmd>("actuator/command", 1);
	// subscribers
	_sub_ad_toggle = this->create_subscription<msg::AdToggle>("vehicle/ad_toggle", 1,
															  std::bind(&VehicleComponent::on_ad_toggle,
																		this, std::placeholders::_1));
	_sub_act_status = this->create_subscription<msg::ActStatus>("actuator/status", 1,
																std::bind(&VehicleComponent::on_act_status,
																		  this, std::placeholders::_1));
	_sub_input = this->create_subscription<msg::ActCmd>("vehicle/input", 1,
														std::bind(&VehicleComponent::on_input,
																  this, std::placeholders::_1));
	_sub_loc_status = this->create_subscription<std_msgs::msg::Int32>("robocar_localization_component/status", 1,
																	  std::bind(&VehicleComponent::on_loc_status,
																				this, std::placeholders::_1));
	_sub_perception_status = this->create_subscription<std_msgs::msg::Int32>("robocar_perception_component/status", 1,
																			 std::bind(&VehicleComponent::on_perception_status,
																					   this, std::placeholders::_1));
	_sub_control = this->create_subscription<msg::ActCmd>("control/command", 1,
														  std::bind(&VehicleComponent::on_control,
																	this, std::placeholders::_1));
}

void VehicleComponent::serve()
{
	auto now = this->get_clock()->now();

	msg::ActCmd act_cmd;
	act_cmd.header.stamp = now;
	act_cmd.mode = ACT_OVERRIDE_NONE;
	act_cmd.steering = 0.0;
	act_cmd.throttle = 0.0;
	act_cmd.brake = 0.0;

	if (status_check(now))
	{
		{
			std::lock_guard<std::mutex> lock(_m_a);

			// init actuation from control
			act_cmd.header.stamp = _act_control.header.stamp;
			act_cmd.steering = _act_control.steering;
			act_cmd.throttle = _act_control.throttle;
			act_cmd.brake = _act_control.brake;

			// partial actuation override
			if (_act_input.mode == ACT_OVERRIDE_PARTIAL)
			{
				act_cmd.mode = ACT_OVERRIDE_PARTIAL;

				if (_act_input.steering != 0.0)
				{
					act_cmd.steering = _act_input.steering;
				}
				if (_act_input.throttle != 0.0)
				{
					act_cmd.throttle = _act_input.throttle;
					act_cmd.brake = 0.0;
				}
				if (_act_input.brake != 0.0)
				{
					act_cmd.brake = _act_input.brake;
				}
			}

			// complete actuation override
			if (_act_input.mode == ACT_OVERRIDE_FULL)
			{
				act_cmd.mode = ACT_OVERRIDE_FULL;
				act_cmd.steering = _act_input.steering;
				act_cmd.throttle = _act_input.throttle;
				act_cmd.brake = _act_input.brake;
			}

			// brake override
			if (act_cmd.brake >= _act_threshold)
			{
				act_cmd.throttle = 0.0;
			}
		}

		// check actuation bounds
		if (act_cmd.throttle > 1.0)
		{
			act_cmd.throttle = 1.0;
		}
		if (act_cmd.throttle < 0.0)
		{
			act_cmd.throttle = 0.0;
		}
		if (act_cmd.brake > 1.0)
		{
			act_cmd.brake = 1.0;
		}
		if (act_cmd.brake < 0.0)
		{
			act_cmd.brake = 0.0;
		}

		// smooth actuation
		act_cmd.steering = (act_cmd.steering * _act_smoothing) + (_prev_act_steering * (1 - _act_smoothing));
		act_cmd.throttle = (act_cmd.throttle * _act_smoothing) + (_prev_act_throttle * (1 - _act_smoothing));
		act_cmd.brake = (act_cmd.brake * _act_smoothing) + (_prev_act_brake * (1 - _act_smoothing));

		// filter out actuation values that are too small
		if (act_cmd.throttle < _act_threshold)
		{
			act_cmd.throttle = 0.0;
		}
		if (act_cmd.brake < _act_threshold)
		{
			act_cmd.brake = 0.0;
		}
	}

	_pub_act_cmd->publish(act_cmd);

	_prev_act_steering = act_cmd.steering;
	_prev_act_throttle = act_cmd.throttle;
	_prev_act_brake = act_cmd.brake;
}

bool VehicleComponent::status_check(rclcpp::Time curr_time)
{
	auto now = robocar::utils::ros_to_unix_ms_time(curr_time);
	auto status = STATUS_OK;
	bool warning_flag = false;
	bool error_flag = false;
	int LOG_PERIOD = 1000;

	msg::Vehicle vehicle;
	vehicle.header.stamp = curr_time;
	auto override_mode = ACT_OVERRIDE_NONE;
	{
		std::lock_guard<std::mutex> lock(_m_a);

		// init vehicle status from actuator status
		vehicle.ad_engaged = _act_status.ad_engaged;
		vehicle.steering_status_stamp = _act_status.steering_status_stamp;
		vehicle.throttle_status_stamp = _act_status.throttle_status_stamp;
		vehicle.brake_status_stamp = _act_status.brake_status_stamp;
		vehicle.steering_status = _act_status.steering_status;
		vehicle.throttle_status = _act_status.throttle_status;
		vehicle.brake_status = _act_status.brake_status;
		vehicle.steering_stamp = _act_status.steering_stamp;
		vehicle.velocity_stamp = _act_status.velocity_stamp;
		vehicle.brake_stamp = _act_status.brake_stamp;
		vehicle.steering = _act_status.steering;
		vehicle.velocity = _act_status.velocity;
		vehicle.brake = _act_status.brake;

		// check input validity
		auto input_stamp = robocar::utils::ros_to_unix_ms_time(_act_input.header.stamp);
		if ((_input_timeout > 0) && ((now - input_stamp) > _input_timeout))
		{
			_act_input.mode = ACT_OVERRIDE_NONE;
		}
		override_mode = _act_input.mode;
	}

	// check actuator status
	if (vehicle.steering_status == STATUS_NONE)
	{
		error_flag = true;
	}
	else if (vehicle.steering_status == STATUS_ERROR)
	{
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD, "steering fault");
	}
	if (vehicle.throttle_status == STATUS_NONE)
	{
		error_flag = true;
	}
	else if (vehicle.throttle_status == STATUS_ERROR)
	{
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD, "throttle fault");
	}
	if (vehicle.brake_status == STATUS_NONE)
	{
		error_flag = true;
	}
	else if (vehicle.brake_status == STATUS_ERROR)
	{
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD, "brake fault");
	}

	// heuristic to check if CAN has been initialized
	bool can_init = ((vehicle.steering_status != STATUS_NONE)
					 || (vehicle.throttle_status != STATUS_NONE)
					 || (vehicle.brake_status != STATUS_NONE));

	// check CAN frames stamp
	if ((vehicle.steering_status != STATUS_NONE)
		&& (_can_steering_timeout > 0) && ((now - vehicle.steering_status_stamp) > _can_steering_timeout))
	{
		vehicle.steering_status = STATUS_TIMEOUT;
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
							  "CAN steering status timeout");
	}
	if ((vehicle.throttle_status != STATUS_NONE)
		&& (_can_speed_timeout > 0) && ((now - vehicle.throttle_status_stamp) > _can_speed_timeout))
	{
		vehicle.throttle_status = STATUS_TIMEOUT;
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
							  "CAN throttle status timeout");
	}
	if ((vehicle.brake_status != STATUS_NONE)
		&& (_can_brake_timeout > 0) && ((now - vehicle.brake_status_stamp) > _can_brake_timeout))
	{
		vehicle.brake_status = STATUS_TIMEOUT;
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
							  "CAN brake status timeout");
	}
	if (can_init && (_can_steering_timeout > 0) && ((now - vehicle.steering_stamp) > _can_steering_timeout))
	{
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
							  "CAN steering timeout");
	}
	if (can_init && (_can_speed_timeout > 0) && ((now - vehicle.velocity_stamp) > _can_speed_timeout))
	{
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
							  "CAN speed timeout");
	}
	if (can_init && (_can_brake_timeout > 0) && ((now - vehicle.brake_stamp) > _can_brake_timeout))
	{
		error_flag = true;
		RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
							  "CAN brake timeout");
	}

	// compute steering speed
	double steering_delta_t = (vehicle.steering_stamp - _prev_steering_stamp) / 1000.0;
	if (steering_delta_t > 0.0)
	{
		_steering_delta[_sd_index] = (vehicle.steering - _prev_steering) / steering_delta_t;
		_prev_steering_stamp = vehicle.steering_stamp;
		_prev_steering = vehicle.steering;
		_sd_index++;
		if (_sd_index > (_steering_delta.size() - 1))
			_sd_index = 0;
	}
	double steering_delta = 0.0;
	for (auto delta : _steering_delta)
		steering_delta += std::abs(delta);
	steering_delta = steering_delta / _steering_delta.size();

	// check steering speed out of limit
	double delta_limit = (-_steering_safety_coef * _velocity) + _max_steering_speed;
	if (delta_limit < _min_steering_speed)
		delta_limit = _min_steering_speed;
	if (steering_delta > delta_limit)
	{
		if (override_mode == ACT_OVERRIDE_FULL) {
			vehicle.steering_status = STATUS_WARNING;
			warning_flag = true;
			RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
								 "steering speed out of limit");
		}
		else {
			vehicle.steering_status = STATUS_ERROR;
			error_flag = true;
			RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), LOG_PERIOD,
								  "steering speed out of limit");
		}
	}

	// update status
	if (warning_flag)
	{
		status = STATUS_WARNING;
	}
	if (error_flag)
	{
		status = STATUS_ERROR;
	}
	this->set_status(status);

	// check if disengage and print errors
	if (vehicle.ad_engaged)
	{
		bool disengage = false;

		if (status == STATUS_ERROR)
		{
			disengage = true;
			RCLCPP_ERROR(this->get_logger(), "disengage AD - vehicle fault");
		}

		if (((_loc_status == STATUS_NONE) || (_loc_status == STATUS_ERROR))
			&& (override_mode != ACT_OVERRIDE_FULL))
		{
			disengage = true;
			RCLCPP_ERROR(this->get_logger(), "disengage AD - localization fault");
		}

		if (((_perception_status == STATUS_NONE) || (_perception_status == STATUS_ERROR))
			&& (override_mode != ACT_OVERRIDE_FULL))
		{
			disengage = true;
			RCLCPP_ERROR(this->get_logger(), "disengage AD - perception fault");
		}

		if (disengage)
		{
			msg::ActToggle act_toggle;
			act_toggle.header.stamp = vehicle.header.stamp;
			act_toggle.toggle = false;
			_pub_act_toggle->publish(act_toggle);
		}
	}

	_pub_vehicle->publish(vehicle);
	return (status != STATUS_ERROR);
}

void VehicleComponent::on_ad_toggle(const msg::AdToggle &ad_toggle)
{
	msg::ActToggle act_toggle;
	act_toggle.header.stamp = this->get_clock()->now();
	act_toggle.toggle = ad_toggle.toggle;
	_pub_act_toggle->publish(act_toggle);
}

void VehicleComponent::on_act_status(const msg::ActStatus &act_status)
{
	std::lock_guard<std::mutex> lock(_m_a);
	_act_status = act_status;
	_velocity = act_status.velocity;
}

void VehicleComponent::on_input(const msg::ActCmd &act_cmd)
{
	std::lock_guard<std::mutex> lock(_m_a);
	_act_input = act_cmd;
}

void VehicleComponent::on_loc_status(const std_msgs::msg::Int32 &status)
{
	_loc_status = status.data;
}

void VehicleComponent::on_perception_status(const std_msgs::msg::Int32 &status)
{
	_perception_status = status.data;
}

void VehicleComponent::on_control(const msg::ActCmd &act_cmd)
{
	std::lock_guard<std::mutex> lock(_m_a);
	_act_control = act_cmd;
}