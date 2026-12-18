/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/localization/localization_component.h"
#include "robocar/core/geodesy.h"

#include <tf2/LinearMath/Quaternion.hpp>

using namespace robocar::localization;

LocalizationComponent::LocalizationComponent(const std::string& name) : robocar::Component(name)
{
	// params
	this->declare_parameter("gnss_timeout", 500);
	this->declare_parameter("gnss_uncertainty", 0.5);

	_gnss_timeout = std::max(static_cast<int>(this->get_parameter("gnss_timeout").as_int()), 0);
	_max_gnss_uncertainty = this->get_parameter("gnss_uncertainty").as_double();
	if (_max_gnss_uncertainty <= 0.0)
	{
		throw std::invalid_argument("'max_gnss_uncertainty' must be > 0.0");
	}

	// transform
	_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

	// publisher
	_pub_loc = this->create_publisher<msg::Localization>("localization/localization", 1);
	// subscriber
	_sub_gnss = this->create_subscription<msg::GNSS>("sensors/gnss", 1,
													 std::bind(&LocalizationComponent::on_gnss,
															   this, std::placeholders::_1));
}

void LocalizationComponent::serve()
{
	auto now = robocar::utils::ros_to_unix_ms_time(this->get_clock()->now());
	auto status = STATUS_OK;

	{
		std::lock_guard<std::mutex> lock(_mtx);

		// check GNSS stamp
		if ((_gnss_timeout > 0) && ((now - _gnss_stamp) > _gnss_timeout))
		{
			status = STATUS_ERROR;
			RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "GNSS timeout");
		}

		// check GNSS accuracy
		if (_gnss_uncertainty > _max_gnss_uncertainty)
		{
			status = STATUS_ERROR;
			RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "inaccurate GNSS position");
		}
	}

	this->set_status(status);
}

void LocalizationComponent::on_gnss(const msg::GNSS &gnss)
{
	{
		std::lock_guard<std::mutex> lock(_mtx);
		_gnss_stamp = robocar::utils::ros_to_unix_ms_time(gnss.header.stamp);
		_gnss_uncertainty = gnss.pos_rms;
	}

	msg::Localization loc;
	loc.header.stamp = gnss.header.stamp;
	loc.header.frame_id = "map";

	double gnss_lat = gnss.lat * M_PI / 180.0;
	double gnss_lon = gnss.lon * M_PI / 180.0;

	// set reference
	if ((!_ref_set) && (_gnss_uncertainty < _max_gnss_uncertainty))
	{
		_ref_lat = gnss_lat;
		_ref_lon = gnss_lon;
		_ref_set = true;
	}
	loc.ref_lat = _ref_lat;
	loc.ref_lon = _ref_lon;

	// projection
	auto pos = geodesy::get_pos(gnss_lat, gnss_lon, _ref_lat, _ref_lon);
	loc.pose.position.x = pos.x();
	loc.pose.position.y = pos.y();
	loc.pose.position.z = 0;

	// compute attitude
	loc.roll = gnss.roll * M_PI / 180.0;
	loc.pitch = -gnss.pitch * M_PI / 180.0; // convert to REP-103 (FLU)
	double yaw = (5 * M_PI / 2) - (gnss.heading * M_PI / 180.0);
	yaw = std::fmod(yaw, 2 * M_PI);
	if (yaw < 0.0)
	{
		yaw += 2 * M_PI;
	}
	loc.yaw = yaw;

	// quaternion
	auto quaternion = tf2::Quaternion(loc.roll, loc.pitch, loc.yaw);
	loc.pose.orientation.x = quaternion.x();
	loc.pose.orientation.y = quaternion.y();
	loc.pose.orientation.z = quaternion.z();
	loc.pose.orientation.w = quaternion.w();

	loc.vel = gnss.velocity;
	loc.accel = gnss.accel_x;
	loc.pos_rms = gnss.pos_rms;

	_pub_loc->publish(loc);

	// publish transform
	geometry_msgs::msg::TransformStamped tf_stamped;
	tf_stamped.header.stamp = loc.header.stamp;
	tf_stamped.header.frame_id = "map";
	tf_stamped.child_frame_id = "vehicle";
	tf_stamped.transform.translation.x = loc.pose.position.x;
	tf_stamped.transform.translation.y = loc.pose.position.y;
	tf_stamped.transform.translation.z = loc.pose.position.z;
	tf_stamped.transform.rotation.x = loc.pose.orientation.x;
	tf_stamped.transform.rotation.y = loc.pose.orientation.y;
	tf_stamped.transform.rotation.z = loc.pose.orientation.z;
	tf_stamped.transform.rotation.w = loc.pose.orientation.w;
	_tf_broadcaster->sendTransform(tf_stamped);
}