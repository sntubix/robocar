/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

#include "robocar/core/robocar.h"
#include "robocar/tod/encoder.hpp"
#include "robocar/tod/quic.hpp"

#include <image_transport/image_transport.hpp>

#include <opencv2/opencv.hpp>

#include <mutex>
#include <condition_variable>

namespace robocar::tod
{
	// status and commands
	static constexpr int AD_ENGAGE_NONE = 2;
	static constexpr int AD_ENGAGE_OFF = 0;
	static constexpr int AD_ENGAGE_ON = 1;
	static constexpr int MODE_NONE = 0;
	static constexpr int MODE_PARTIAL = 1;
	static constexpr int MODE_FULL = 2;
	static constexpr int GEAR_P = 0;
	static constexpr int GEAR_N = 1;
	static constexpr int GEAR_D = 2;
	static constexpr int GEAR_R = 3;
	static constexpr int PARKING_BRAKE_OFF = 0;
	static constexpr int PARKING_BRAKE_ON = 1;
	static constexpr int LIGHTS_DAY = 0;
	static constexpr int LIGHTS_LOW = 1;
	static constexpr int LIGHTS_HIGH = 2;
	static constexpr int INDICATOR_OFF = 0;
	static constexpr int INDICATOR_LEFT = 1;
	static constexpr int INDICATOR_RIGHT = 2;
	static constexpr int INDICATOR_WARN = 3;
	static constexpr int HORN_OFF = 0;
	static constexpr int HORN_ON = 1;
	static constexpr int DOORS_CLOSE = 0;
	static constexpr int DOORS_OPEN = 1;

	class VehicleData {
	public:
		VehicleData() {}

		uint64_t stamp = 0;
		uint64_t quic_delivery_rate = 0;
		int stream_bitrate = 0;
		int ad_engaged = AD_ENGAGE_OFF;
		int fix_quality = 0;
		double pos_rms = 0.0;
		double lat = 0.0;
		double lon = 0.0;
		double alt = 0.0;
		double roll = 0.0;
		double pitch = 0.0;
		double yaw = 0.0;
		double steering = 0.0;
		double steering_n = 0.0;
		double speed = 0.0;
		double brake = 0.0;
		double angular_rate_x = 0.0;
		double angular_rate_y = 0.0;
		double angular_rate_z = 0.0;
		double accel_x = 0.0;
		double accel_y = 0.0;
		double accel_z = 0.0;

		// unsupported for now
		int gear = GEAR_N;
		int parking_brake = PARKING_BRAKE_OFF;
		int lights = LIGHTS_DAY;
		int turn_indicator = INDICATOR_OFF;
		int horn = HORN_OFF;
		int doors = DOORS_CLOSE;
		int battery = 100;
		int cpu_load = 0;
		int cpu_temp = 0;
		int system_temp = 0;

		std::vector<uint8_t> to_bytes();
	};

	class TODComponent : public robocar::Component
	{
	public:
		TODComponent(const std::string& name);

		void serve() override;

	private:
		// params
		double _target_velocity = 0.0;
		double _sl_threshold = 0.95;
		double _sl_smoothing = 0.75;
		double _max_steering = 0.57;
		double _max_throttle = 1.0;
		double _max_brake = 1.0;
		int _stream_width = 1280;
		int _stream_height = 720;
		int _stream_framerate = 30;
		int _stream_bitrate_max = 3000;
		int _stream_bitrate_min = 500;
		std::string _stream_codec = "av1";
		uint8_t _stream_codec_b = 0;

		// vehicle data
		double _prev_throttle = 0.0;
		std::mutex _m_v;
		VehicleData _vehicle_data;
		// cameras
		uint64_t _cam_period = 30;
		uint64_t _prev_cam_front_stamp = 0;
		uint64_t _prev_cam_cabin_stamp = 0;
		std::mutex _m_c;
		cv::Mat _cv_cam_cabin;

		// QUIC
		static constexpr uint64_t QUIC_TYPE_SYNC = 0;
		static constexpr uint64_t QUIC_TYPE_COMMAND = 1;
		static constexpr uint64_t QUIC_TYPE_TELEMETRY = 2;
		static constexpr uint64_t QUIC_TYPE_CAMERA = 3;
		std::unique_ptr<QuicServer> _quic;
		std::mutex _m_q;
		std::condition_variable _cv_q;
		std::vector<uint8_t> _tod_msg;

		// dynamic bitrate
		uint64_t _stream_bitrate_stamp = 0;
		uint64_t _stream_bitrate_r_stamp = 0;
		int _stream_bitrate = 3000;

		// encoder
		int64_t _encoder_pts = 0;
		std::map<int64_t, std::vector<uint64_t>> _encoder_stamps;
		std::shared_ptr<Encoder> _encoder;
		bool _quic_frame_drop = false;

		// publishers
		rclcpp::Publisher<msg::AdToggle>::SharedPtr _pub_ad_toggle;
		rclcpp::Publisher<msg::ActCmd>::SharedPtr _pub_input;

		// subscribers
		rclcpp::CallbackGroup::SharedPtr _cg_cam_front;
		rclcpp::CallbackGroup::SharedPtr _cg_cam_cabin;
		rclcpp::Subscription<msg::Vehicle>::SharedPtr _sub_vehicle;
		rclcpp::Subscription<msg::GNSS>::SharedPtr _sub_gnss;
		image_transport::Subscriber _sub_cam_front;
		image_transport::Subscriber _sub_cam_cabin;

		void update_bitrate(bool frame_drop);
		void on_encoder_packet(int64_t pts, const uint8_t* data, int size);
		void on_quic_msg(uint64_t type, const std::vector<uint8_t>& data);
		void on_tod_msg(const std::vector<uint8_t>& tod_msg, double curr_vel);

		void on_vehicle(const msg::Vehicle& vehicle);
		void on_gnss(const msg::GNSS& gnss);
		void on_cam_front(const sensor_msgs::msg::Image::ConstSharedPtr& img);
		void on_cam_cabin(const sensor_msgs::msg::Image::ConstSharedPtr& img);
	};
}