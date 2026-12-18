/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/tod/tod_component.h"

#include <cv_bridge/cv_bridge.hpp>

#include <nlohmann/json.hpp>

using namespace robocar::tod;

std::vector<uint8_t> VehicleData::to_bytes()
{
    nlohmann::json data;

    data["stamp"] = stamp;
    data["quic_delivery_rate"] = quic_delivery_rate;
    data["stream_bitrate"] = stream_bitrate;
    data["ad_engaged"] = ad_engaged;
    data["fix_quality"] = fix_quality;
    data["pos_rms"] = pos_rms;
    data["lat"] = lat;
    data["lon"] = lon;
    data["alt"] = alt;
    data["roll"] = roll;
    data["pitch"] = pitch;
    data["yaw"] = yaw;
    data["steering"] = steering;
    data["steering_n"] = steering_n;
    data["speed"] = speed;
    data["brake"] = brake;
    data["angular_rate_x"] = angular_rate_x;
    data["angular_rate_y"] = angular_rate_y;
    data["angular_rate_z"] = angular_rate_z;
    data["accel_x"] = accel_x;
    data["accel_y"] = accel_y;
    data["accel_z"] = accel_z;

    data["gear"] = gear;
    data["parking_brake"] = parking_brake;
    data["lights"] = lights;
    data["turn_indicator"] = turn_indicator;
    data["horn"] = horn;
    data["doors"] = doors;
    data["battery"] = battery;
    data["cpu_load"] = cpu_load;
    data["cpu_temp"] = cpu_temp;
    data["system_temp"] = system_temp;

    return nlohmann::json::to_cbor(data);
}

TODComponent::TODComponent(const std::string& name) : robocar::Component(name)
{
    // params
    this->declare_parameter("target_speed", 20.0);
    this->declare_parameter("speed_limiter_threshold", 0.95);
    this->declare_parameter("speed_limiter_smoothing", 0.75);
    this->declare_parameter("max_steering", 0.57);
    this->declare_parameter("max_throttle", 0.6);
    this->declare_parameter("max_brake", 0.5);
    this->declare_parameter("stream_width", 1280);
    this->declare_parameter("stream_height", 720);
    this->declare_parameter("stream_framerate", 30);
    this->declare_parameter("stream_bitrate", 3000);
    this->declare_parameter("stream_bitrate_min", 500);
    this->declare_parameter("stream_codec", "av1");
    this->declare_parameter("quic_port", 8554);
    this->declare_parameter("quic_cert", std::string("robocar.crt"));
    this->declare_parameter("quic_key", std::string("robocar.key"));

    _target_velocity = this->get_parameter("target_speed").as_double() / 3.6;
    if (_target_velocity <= 0.0)
    {
        throw std::invalid_argument("'target_speed' must be > 0.0");
    }
    _sl_threshold = this->get_parameter("speed_limiter_threshold").as_double();
    if ((_sl_threshold <= 0.0) || (_sl_threshold > 1.0)) {
        throw std::invalid_argument("'speed_limiter_threshold' must belong to ]0.0, 1.0]");
    }
    _sl_smoothing = this->get_parameter("speed_limiter_smoothing").as_double();
    if ((_sl_smoothing < 0.0) || (_sl_smoothing >= 1.0)) {
        throw std::invalid_argument("'speed_limiter_smoothing' must belong to [0.0, 1.0[");
    }
    _max_steering = this->get_parameter("max_steering").as_double();
    if (_max_steering <= 0.0) {
        throw std::invalid_argument("'max_steering' must be > 0.0");
    }
    _max_throttle = this->get_parameter("max_throttle").as_double();
    if ((_max_throttle <= 0.0) || (_max_throttle > 1.0)) {
        throw std::invalid_argument("'max_throttle' must belong to ]0.0, 1.0]");
    }
    _max_brake = this->get_parameter("max_brake").as_double();
    if ((_max_brake <= 0.0) || (_max_brake > 1.0)) {
        throw std::invalid_argument("'max_brake' must belong to ]0.0, 1.0]");
    }
    _stream_width = this->get_parameter("stream_width").as_int();
    if ((_stream_width < 128) || (_stream_width > 3840)) {
        throw std::invalid_argument("'stream_width' must belong to [128, 3840]");
    }
    _stream_height = this->get_parameter("stream_height").as_int();
    if ((_stream_height < 72) || (_stream_height > 2160)) {
        throw std::invalid_argument("'stream_height' must belong to [72, 2160]");
    }
    _stream_framerate = this->get_parameter("stream_framerate").as_int();
    if ((_stream_framerate < 1) || (_stream_framerate > 60)) {
        throw std::invalid_argument("'stream_framerate' must belong to [1, 60]");
    }
    _stream_bitrate_max = this->get_parameter("stream_bitrate").as_int();
    if ((_stream_bitrate_max < 100) || (_stream_bitrate_max > 20000)) {
        throw std::invalid_argument("'stream_bitrate' must belong to [100, 20000]");
    }
    _stream_bitrate_min = this->get_parameter("stream_bitrate_min").as_int();
    if ((_stream_bitrate_min < 100) || (_stream_bitrate_min > _stream_bitrate_max)) {
        throw std::invalid_argument("'stream_bitrate_min' must belong to [100, stream_bitrate]");
    }
    auto _stream_codec = this->get_parameter("stream_codec").as_string();
    if (_stream_codec == "av1")
    {
        _stream_codec_b = 0;

    }
    else if (_stream_codec == "h264")
    {
        _stream_codec_b = 1;
    }
    else
    {
        throw std::invalid_argument("unsupported stream codec: " + _stream_codec);
    }
    const auto quic_port = this->get_parameter("quic_port").as_int();
    if (quic_port < 0)
    {
        throw std::invalid_argument("'quic_port' must be > 0");
    }
    const auto quic_cert = this->get_parameter("quic_cert").as_string();
    if (quic_cert.empty())
    {
        throw std::invalid_argument("invalid 'quic_cert'");
    }
    const auto quic_key = this->get_parameter("quic_key").as_string();
    if (quic_key.empty())
    {
        throw std::invalid_argument("invalid 'quic_key'");
    }

    // init QUIC server
    _quic = std::make_unique<QuicServer>(quic_cert, quic_key, quic_port, "robocar");
    _quic->add_streams(QUIC_TYPE_TELEMETRY, true, 2);
    _quic->add_streams(QUIC_TYPE_CAMERA, true, 2);
    _quic->set_recv_callback([this](uint64_t type, const std::vector<uint8_t>& data) {
        on_quic_msg(type, data);
    });
    // QUIC spin thread
    this->register_thread([this]() {
        while (this->keep_running())
        {
            _quic->spin_once();
        }
        _cv_q.notify_all();
    });
    // QUIC callback thread
    this->register_thread([this]() {
        while (this->keep_running())
        {
            std::vector<uint8_t> tod_msg;
            {
                std::unique_lock<std::mutex> lock(_m_q);
                _cv_q.wait(lock, [this]() {
                    return !this->keep_running() || !_tod_msg.empty();
                });

                tod_msg = std::move(_tod_msg);
                _tod_msg.clear();
            }

            double curr_vel = 0.0;
            {
                std::lock_guard<std::mutex> lock(_m_v);
                curr_vel = _vehicle_data.speed;
            }

            on_tod_msg(tod_msg, curr_vel);
        }
    });

    // compute camera period
    _cam_period = (uint64_t)std::round(0.8 * (1000.0 / _stream_framerate));

    // set frame dimensions to multiples of 32 (required by HW encoders)
    _stream_width  = (_stream_width  + 31) & ~31;
    _stream_height = (_stream_height + 31) & ~31;

    // init encoder
    _stream_bitrate = _stream_bitrate_max;
    _vehicle_data.stream_bitrate = _stream_bitrate;
    _encoder = std::make_shared<Encoder>(_stream_width, _stream_height,
                                         _stream_framerate, _stream_bitrate,
                                         _stream_codec, "bgr");
    RCLCPP_INFO(this->get_logger(), "encoding frames using: %s", _encoder->name().c_str());

    // publishers
    _pub_ad_toggle = this->create_publisher<msg::AdToggle>("vehicle/ad_toggle", 1);
    _pub_input = this->create_publisher<msg::ActCmd>("vehicle/input", 1);

    // subscribers
    rclcpp::SubscriptionOptions sub_options;
    _cg_cam_front = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    _cg_cam_cabin = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    _sub_vehicle = this->create_subscription<msg::Vehicle>("vehicle/status", 1,
                                                           std::bind(&TODComponent::on_vehicle,
                                                                     this, std::placeholders::_1));
    _sub_gnss = this->create_subscription<msg::GNSS>("sensors/gnss", 1,
                                                     std::bind(&TODComponent::on_gnss,
                                                               this, std::placeholders::_1));
    sub_options.callback_group = _cg_cam_front;
    _sub_cam_front = image_transport::create_subscription(*this, "sensors/cam_front",
                                                          std::bind(&TODComponent::on_cam_front, this, std::placeholders::_1),
                                                          "raw", rclcpp::SensorDataQoS().keep_last(1), sub_options);
    sub_options.callback_group = _cg_cam_cabin;
    _sub_cam_cabin = image_transport::create_subscription(*this, "sensors/cam_cabin",
                                                          std::bind(&TODComponent::on_cam_cabin, this, std::placeholders::_1),
                                                          "raw", rclcpp::SensorDataQoS().keep_last(1), sub_options);
}

void TODComponent::serve()
{
    // send telemetry data
    const QuicStats quic_stats = _quic->stats();
    std::vector<uint8_t> payload;
    {
        std::lock_guard<std::mutex> lock(_m_v);
        _vehicle_data.quic_delivery_rate = quic_stats.delivery_rate * 8 / 1000; // convert to kbps
        payload = _vehicle_data.to_bytes();
    }
    _quic->send(QUIC_TYPE_TELEMETRY, payload);
}

void TODComponent::on_encoder_packet(int64_t pts, const uint8_t* data, int size)
{
    if ((size < 1) || (pts < 0))
    {
        return;
    }

    // retrieve corresponding frame stamps
    const auto it = _encoder_stamps.find(pts);
    if (it == _encoder_stamps.end())
    {
        return;
    }
    const std::vector<uint64_t>& stamps = it->second;
    if (stamps.size() < 2)
    {
        return;
    }

    constexpr size_t stamp_size = sizeof(uint64_t);
    constexpr size_t codec_size = sizeof(_stream_codec_b);
    constexpr size_t framerate_size = sizeof(uint8_t);
    constexpr size_t pts_size = sizeof(uint64_t);
    const size_t total_size = (3 * stamp_size) + codec_size + framerate_size + pts_size + static_cast<size_t>(size);

    // init payload
    auto q_payload = std::vector<uint8_t>();
    q_payload.reserve(total_size);

    // add stamp_0
    const uint64_t stamp_0 = htole64(stamps[0]);
    const auto stamp_0_b = reinterpret_cast<const uint8_t*>(&stamp_0);
    q_payload.insert(q_payload.end(), stamp_0_b, stamp_0_b + stamp_size);

    // add stamp_1
    const uint64_t stamp_1 = htole64(stamps[1]);
    const auto stamp_1_b = reinterpret_cast<const uint8_t*>(&stamp_1);
    q_payload.insert(q_payload.end(), stamp_1_b, stamp_1_b + stamp_size);

    // reserve space for stamp_2
    const size_t stamp_2_offset = q_payload.size();
    q_payload.insert(q_payload.end(), stamp_size, 0);

    // add codec type
    q_payload.push_back(_stream_codec_b);

    // add framerate
    q_payload.push_back(static_cast<uint8_t>(_stream_framerate));

    // add pts
    const uint64_t pts_le = htole64(static_cast<uint64_t>(pts));
    const auto pts_b = reinterpret_cast<const uint8_t*>(&pts_le);
    q_payload.insert(q_payload.end(), pts_b, pts_b + pts_size);

    // add data
    q_payload.insert(q_payload.end(), data, data + static_cast<size_t>(size));

    // compute and add stamp_2
    const uint64_t stamp_2 = htole64(robocar::utils::ros_to_unix_ms_time(this->get_clock()->now()));
    std::memcpy(q_payload.data() + stamp_2_offset, &stamp_2, stamp_size);

    if (!_quic->send(QUIC_TYPE_CAMERA, q_payload))
    {
        _quic_frame_drop = true;
    }
}

void TODComponent::update_bitrate(bool frame_drop)
{
    auto now = robocar::utils::ros_to_unix_ms_time(this->get_clock()->now());

    // check connected
    const QuicStats quic_stats = _quic->stats();
    if (!quic_stats.connected)
    {
        return;
    }

    int bitrate = _stream_bitrate;
    const uint64_t delivery_rate = quic_stats.delivery_rate * 8 / 1000; // convert to kbps
    if (frame_drop)
    {
        // check bitrate reduction window
        if ((now - _stream_bitrate_r_stamp) < 1000)
        {
            return;
        }

        // reduce bitrate
        double r_bitrate = 0.7 * _stream_bitrate;
        if (delivery_rate > 0)
        {
            r_bitrate = std::min(0.85 * delivery_rate, r_bitrate);
        }
        bitrate = std::max(static_cast<int>(r_bitrate), _stream_bitrate_min);
        _stream_bitrate_r_stamp = now;
    }
    else if (_stream_bitrate < _stream_bitrate_max)
    {
        // gradually increase bitrate when no drop occurred for a while
        if (((now - _stream_bitrate_r_stamp) < 3000) ||
            ((now - _stream_bitrate_stamp) < 2000))
        {
            return;
        }
        bitrate = std::min(static_cast<int>(1.1 * _stream_bitrate), _stream_bitrate_max);
    }

    // update bitrate
    if (bitrate != _stream_bitrate)
    {
        _encoder->set_bitrate(bitrate);
        _stream_bitrate = bitrate;
        _stream_bitrate_stamp = now;

        {
            std::lock_guard<std::mutex> lock(_m_v);
            _vehicle_data.stream_bitrate = _stream_bitrate;
        }

        RCLCPP_INFO(this->get_logger(), "stream bitrate set to %d kbps (delivery rate: %lu kbps, rtt: %lu ms)",
                    _stream_bitrate, delivery_rate, quic_stats.rtt / 1000000);
    }
}

void TODComponent::on_quic_msg(uint64_t type, const std::vector<uint8_t>& data)
{
    if (type == QUIC_TYPE_SYNC)
    {
        // t1
        const uint64_t t1 = htole64(robocar::utils::ros_to_unix_ns_time(this->get_clock()->now()));

        // init payload
        auto q_payload = std::vector<uint8_t>();
        q_payload.reserve(3 * sizeof(uint64_t));

        // add t0
        q_payload.insert(q_payload.end(), data.begin(), data.end());

        // add t1
        const auto t1_b = reinterpret_cast<const uint8_t*>(&t1);
        q_payload.insert(q_payload.end(), t1_b, t1_b + sizeof(t1));

        // add t2
        const uint64_t t2 = htole64(robocar::utils::ros_to_unix_ns_time(this->get_clock()->now()));
        const auto t2_b = reinterpret_cast<const uint8_t*>(&t2);
        q_payload.insert(q_payload.end(), t2_b, t2_b + sizeof(t2));

        _quic->send(QUIC_TYPE_SYNC, q_payload);
    }

    if (type == QUIC_TYPE_COMMAND)
    {
        {
            std::lock_guard<std::mutex> lock(_m_q);
            _tod_msg = data;
        }
        _cv_q.notify_one();
    }
}

void TODComponent::on_tod_msg(const std::vector<uint8_t>& tod_msg, double curr_vel)
{
    if (tod_msg.empty())
    {
        return;
    }

    nlohmann::json tod_json;

    try
    {
        tod_json = nlohmann::json::from_cbor(tod_msg);
    }
    catch (const std::exception& e)
    {
        auto err = "unable to parse TOD msg\n" + std::string(e.what());
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10000, err.c_str());
        return;
    }

    // stamp
    if (!tod_json.contains("stamp") || !tod_json["stamp"].is_number_unsigned())
    {
        return;
    }

    // AD engage
    if (!tod_json.contains("ad_engage") || !tod_json["ad_engage"].is_number_integer())
    {
        return;
    }
    int ad_engage = tod_json["ad_engage"].get<int>();
    if ((ad_engage == AD_ENGAGE_OFF) || (ad_engage == AD_ENGAGE_ON))
    {
        msg::AdToggle ad_toggle;
        ad_toggle.toggle = ad_engage;
        if (_pub_ad_toggle)
        {
            _pub_ad_toggle->publish(ad_toggle);
        }
    }

    // mode
    if (!tod_json.contains("mode") || !tod_json["mode"].is_number_integer())
    {
        return;
    }
    int mode = tod_json["mode"].get<int>();
    if (mode == MODE_PARTIAL)
    {
        mode = ACT_OVERRIDE_PARTIAL;
    }
    else if (mode == MODE_FULL)
    {
        mode = ACT_OVERRIDE_FULL;
    }
    else
    {
        mode = ACT_OVERRIDE_NONE;
    }

    // gear
    if (!tod_json.contains("gear") || !tod_json["gear"].is_number_integer())
    {
        return;
    }

    // steering
    if (!tod_json.contains("steering") || !tod_json["steering"].is_number())
    {
        return;
    }
    double steering = tod_json["steering"].get<double>();
    steering = steering * _max_steering;
    if (steering > _max_steering)
    {
        steering = _max_steering;
    }
    if (steering < -_max_steering)
    {
        steering = -_max_steering;
    }

    // steering torque
    // if (!tod_json.contains("steering_torque") || !tod_json["steering_torque"].is_number())
    // {
    //     return;
    // }

    // speed
    // if (!tod_json.contains("speed") || !tod_json["speed"].is_number())
    // {
    //     return;
    // }

    // throttle
    if (!tod_json.contains("throttle") || !tod_json["throttle"].is_number())
    {
        return;
    }
    double throttle = tod_json["throttle"].get<double>();
    if (throttle < 0.0)
    {
        throttle = 0.0;
    }
    if (throttle > _max_throttle)
    {
        throttle = _max_throttle;
    }

    // basic speed limiter
    if (curr_vel > (_sl_threshold * _target_velocity))
    {
        throttle = _sl_smoothing * _prev_throttle;
    }
    else
    {
        throttle = (1.0 - _sl_smoothing) * throttle + _sl_smoothing * _prev_throttle;
    }
    _prev_throttle = throttle;

    // brake
    if (!tod_json.contains("brake") || !tod_json["brake"].is_number())
    {
        return;
    }
    double brake = tod_json["brake"].get<double>();
    if (brake < 0.0)
    {
        brake = 0.0;
    }
    if (brake > _max_brake)
    {
        brake = _max_brake;
    }

    // parking brake
    if (!tod_json.contains("parking_brake") || !tod_json["parking_brake"].is_number_integer())
    {
        return;
    }

    // lights
    if (!tod_json.contains("lights") || !tod_json["lights"].is_number_integer())
    {
        return;
    }

    // turn indicator
    if (!tod_json.contains("turn_indicator") || !tod_json["turn_indicator"].is_number_integer())
    {
        return;
    }

    // horn
    if (!tod_json.contains("horn") || !tod_json["horn"].is_number_integer())
    {
        return;
    }

    // doors
    if (!tod_json.contains("doors") || !tod_json["doors"].is_number_integer())
    {
        return;
    }

    msg::ActCmd act_cmd;
    act_cmd.header.stamp = this->get_clock()->now();
    act_cmd.mode = mode;
    act_cmd.steering = steering;
    act_cmd.throttle = throttle;
    act_cmd.brake = brake;
    if (_pub_input)
    {
        _pub_input->publish(act_cmd);
    }
}

void TODComponent::on_vehicle(const msg::Vehicle &vehicle)
{
    std::lock_guard<std::mutex> lock(_m_v);

    _vehicle_data.ad_engaged = vehicle.ad_engaged;
    _vehicle_data.steering = vehicle.steering;
    _vehicle_data.steering_n = vehicle.steering / _max_steering;
    //_vehicle_data.speed = vehicle.velocity;
    _vehicle_data.brake = vehicle.brake;
}

void TODComponent::on_gnss(const msg::GNSS &gnss)
{
    std::lock_guard<std::mutex> lock(_m_v);

    _vehicle_data.stamp = robocar::utils::ros_to_unix_ms_time(gnss.header.stamp);
    _vehicle_data.fix_quality = gnss.fix_quality;
    _vehicle_data.pos_rms = gnss.pos_rms;
    _vehicle_data.lat = gnss.lat;
    _vehicle_data.lon = gnss.lon;
    _vehicle_data.alt = gnss.altitude;
    _vehicle_data.roll = gnss.roll;
    _vehicle_data.pitch = gnss.pitch;
    _vehicle_data.yaw = gnss.heading;
    _vehicle_data.speed = gnss.velocity;
    _vehicle_data.angular_rate_x = gnss.angular_rate_x;
    _vehicle_data.angular_rate_y = gnss.angular_rate_y;
    _vehicle_data.angular_rate_z = gnss.angular_rate_z;
    _vehicle_data.accel_x = gnss.accel_x;
    _vehicle_data.accel_y = gnss.accel_y;
    _vehicle_data.accel_z = gnss.accel_z;
}

void TODComponent::on_cam_front(const sensor_msgs::msg::Image::ConstSharedPtr& img)
{
    // check image
    if (img->encoding.empty() || img->data.empty())
    {
        return;
    }

    // throttle to framerate
    auto cam_front_stamp = robocar::utils::ros_to_unix_ms_time(img->header.stamp);
    if (cam_front_stamp < _prev_cam_front_stamp)
    {
        _prev_cam_front_stamp = cam_front_stamp;
        return;
    }
    if ((cam_front_stamp - _prev_cam_front_stamp) < _cam_period)
    {
        return;
    }
    else
    {
        _prev_cam_front_stamp = cam_front_stamp;
    }

    // convert to cv image
    auto cv_cam_front = cv_bridge::toCvCopy(*img, sensor_msgs::image_encodings::BGR8);

    // resize if necessary
    if ((cv_cam_front->image.cols != _stream_width) || (cv_cam_front->image.rows != _stream_height))
    {
        cv::resize(cv_cam_front->image, cv_cam_front->image, cv::Size(_stream_width, _stream_height));
    }

    {
        std::lock_guard<std::mutex> lock(_m_c);

        if (!_cv_cam_cabin.empty())
        {
            // overlay cabin frame in the upper right corner of the front frame
            const int x1 = cv_cam_front->image.cols - _cv_cam_cabin.cols;
            _cv_cam_cabin.copyTo(cv_cam_front->image(cv::Rect(x1, 0, _cv_cam_cabin.cols, _cv_cam_cabin.rows)));
        }
    }

    try
    {
        // save frame stamps
        _encoder_stamps[_encoder_pts] = {
            robocar::utils::ros_to_unix_ms_time(img->header.stamp),
            robocar::utils::ros_to_unix_ms_time(this->get_clock()->now())
        };

        // retrieve frame drop
        const bool frame_drop = _quic_frame_drop;
        _quic_frame_drop = false;

        // update bitrate
        update_bitrate(frame_drop);

        // encode frame
        _encoder->encode(_encoder_pts, cv_cam_front->image,
                         [this](int64_t pts, const uint8_t* data, int size) {
            on_encoder_packet(pts, data, size);
        }, frame_drop);
        _encoder_pts += 1;

        // bound stamps map
        while (_encoder_stamps.size() > static_cast<size_t>(_stream_framerate))
        {
            _encoder_stamps.erase(_encoder_stamps.begin());
        }

        // check encoder reset
        if (_encoder_pts == INT64_MAX)
        {
            _encoder_pts = 0;
            _encoder_stamps.clear();
            _encoder = std::make_shared<Encoder>(_stream_width, _stream_height,
                                                 _stream_framerate, _stream_bitrate,
                                                 _stream_codec, "bgr");
        }
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, e.what());
    }
}

void TODComponent::on_cam_cabin(const sensor_msgs::msg::Image::ConstSharedPtr& img)
{
    // check image
    if (img->encoding.empty() || img->data.empty())
    {
        return;
    }

    // throttle to framerate
    auto cam_cabin_stamp = robocar::utils::ros_to_unix_ms_time(img->header.stamp);
    if (cam_cabin_stamp < _prev_cam_cabin_stamp)
    {
        _prev_cam_cabin_stamp = cam_cabin_stamp;
        return;
    }
    if ((cam_cabin_stamp - _prev_cam_cabin_stamp) < _cam_period)
    {
        return;
    }
    _prev_cam_cabin_stamp = cam_cabin_stamp;

    // convert to cv image
    const auto cv_cam_cabin = cv_bridge::toCvShare(img, sensor_msgs::image_encodings::BGR8);

    // resize
    constexpr double scale = 0.3;
    const cv::Size cv_size(static_cast<int>(_stream_width * scale),
                           static_cast<int>(_stream_height * scale));
    cv::Mat cv_mat;
    cv::resize(cv_cam_cabin->image, cv_mat, cv_size);

    {
        std::lock_guard<std::mutex> lock(_m_c);
        _cv_cam_cabin = std::move(cv_mat);
    }
}
