/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#include "robocar/drivers/camera/camera_component.h"

#include <cv_bridge/cv_bridge.hpp>

#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>

using namespace robocar::drivers::camera;

struct CamConfig {
    uint32_t fourcc;
    int width;
    int height;
    double framerate;
};

static std::vector<CamConfig> get_cam_configs(const std::string& device)
{
    std::vector<CamConfig> configs;

    // open device
    int fd = ::open(device.c_str(), O_RDWR);
    if (fd < 0)
    {
        return configs;
    }

    // enumerate formats
    v4l2_fmtdesc fmtdesc = {};
    fmtdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    for (fmtdesc.index = 0; ioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) == 0; fmtdesc.index++)
    {
        // enumerate frame sizes for a given format
        v4l2_frmsizeenum frmsize = {};
        frmsize.pixel_format = fmtdesc.pixelformat;
        for (frmsize.index = 0; ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &frmsize) == 0; frmsize.index++)
        {
            if (frmsize.type != V4L2_FRMSIZE_TYPE_DISCRETE)
            {
                continue;
            }

            // enumerate framerates for a given frame format and size
            v4l2_frmivalenum frmival = {};
            frmival.pixel_format = fmtdesc.pixelformat;
            frmival.width = frmsize.discrete.width;
            frmival.height = frmsize.discrete.height;
            for (frmival.index = 0; ioctl(fd, VIDIOC_ENUM_FRAMEINTERVALS, &frmival) == 0; frmival.index++)
            {
                if (frmival.type != V4L2_FRMIVAL_TYPE_DISCRETE)
                {
                    continue;
                }
                if ((frmival.discrete.denominator <= 0) || (frmival.discrete.numerator <= 0))
                {
                    continue;
                }

                // append config
                double framerate = static_cast<double>(frmival.discrete.denominator) / frmival.discrete.numerator;
                configs.push_back({fmtdesc.pixelformat, (int)frmsize.discrete.width,
                                  (int)frmsize.discrete.height, framerate});
            }
        }
    }

    ::close(fd);
    return configs;
}

static std::string fourcc_to_gstcap(uint32_t fourcc)
{
    switch (fourcc)
    {
        case V4L2_PIX_FMT_MJPEG:
            return "image/jpeg";
        case V4L2_PIX_FMT_JPEG:
            return "image/jpeg";
        case V4L2_PIX_FMT_YUYV:
            return "video/x-raw,format=YUY2";
        case V4L2_PIX_FMT_NV12:
            return "video/x-raw,format=NV12";
        case V4L2_PIX_FMT_UYVY:
            return "video/x-raw,format=UYVY";
        default:
            return "";
    }
}

CameraComponent::CameraComponent(const std::string& name) : robocar::Component(name)
{
    // params
    this->declare_parameter("cam_front_id", 0);
    this->declare_parameter("cam_front_width", 1280);
    this->declare_parameter("cam_front_height", 720);
    this->declare_parameter("cam_front_flip", false);
    this->declare_parameter("cam_cabin_id", 2);
    this->declare_parameter("cam_cabin_width", 1280);
    this->declare_parameter("cam_cabin_height", 720);
    this->declare_parameter("cam_cabin_flip", false);

    _cam_front_id = this->get_parameter("cam_front_id").as_int();
    _cam_front_width = this->get_parameter("cam_front_width").as_int();
    if (_cam_front_width < 1)
    {
        throw std::invalid_argument("'cam_front_width' must be > 1");
    }
    _cam_front_height = this->get_parameter("cam_front_height").as_int();
    if (_cam_front_height < 1)
    {
        throw std::invalid_argument("'cam_front_height' must be > 1");
    }
    _cam_front_flip = this->get_parameter("cam_front_flip").as_bool();
    _cam_cabin_id = this->get_parameter("cam_cabin_id").as_int();
    _cam_cabin_width = this->get_parameter("cam_cabin_width").as_int();
    if (_cam_cabin_width < 1)
    {
        throw std::invalid_argument("'cam_cabin_width' must be > 1");
    }
    _cam_cabin_height = this->get_parameter("cam_cabin_height").as_int();
    if (_cam_cabin_height < 1)
    {
        throw std::invalid_argument("'cam_cabin_height' must be > 1");
    }
    _cam_cabin_flip = this->get_parameter("cam_cabin_flip").as_bool();

    // camera stamps
    _cam_front_stamp = this->get_clock()->now();
	_cam_cabin_stamp = this->get_clock()->now();

    // open camera front
    if (_cam_front_id >= 0)
    {
        if (!open(_cam_front, _cam_front_id, _cam_front_width, _cam_front_height))
        {
            throw std::runtime_error("unable to open camera using id: " + std::to_string(_cam_front_id));
        }
    }

    // open camera cabin
    if (_cam_cabin_id >= 0)
    {
        if (!open(_cam_cabin, _cam_cabin_id, _cam_cabin_width, _cam_cabin_height))
        {
            throw std::runtime_error("unable to open camera using id: " + std::to_string(_cam_cabin_id));
        }
    }

    // capture thread
    this->register_thread([this]() { capture(); });

    // publishers
    _pub_cam_front = image_transport::create_publisher(*this, "sensors/cam_front", 1);
    _pub_cam_cabin = image_transport::create_publisher(*this, "sensors/cam_cabin", 1);
}

bool CameraComponent::open(cv::VideoCapture& cap, int id, int width, int height)
{
    // get camera configurations
    std::string device = "/dev/video" + std::to_string(id);
    auto cam_configs = get_cam_configs(device);
    if (cam_configs.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "no usable camera configuration reported by %s", device.c_str());
        return false;
    }

    // order of prefered pixel formats
    std::vector<uint32_t> pix_fmts = {
        V4L2_PIX_FMT_MJPEG,
        V4L2_PIX_FMT_YUYV,
        V4L2_PIX_FMT_NV12,
        V4L2_PIX_FMT_UYVY
    };

    // order of prefered framerates
    std::vector<double> framerates = {60.0, 30.0};

    const CamConfig* cam_config = nullptr;
    for (auto pix_fmt : pix_fmts)
    {
        // find best camera configuration
        for (auto framerate : framerates)
        {
            for (const auto& c : cam_configs)
            {
                if ((c.fourcc != pix_fmt) || (c.width != width) || (c.height != height))
                {
                    continue;
                }

                if (std::round(c.framerate) == framerate)
                {
                    cam_config = &c;
                    break;
                }
            }

            if (cam_config)
            {
                break;
            }
        }

        // fallback to highest framerate found
        if (!cam_config)
        {
            for (const auto& c : cam_configs)
            {
                if ((c.fourcc != pix_fmt) || (c.width != width) || (c.height != height))
                {
                    continue;
                }

                if (!cam_config || (c.framerate > cam_config->framerate))
                {
                    cam_config = &c;
                }
            }
        }

        if (cam_config)
        {
            break;
        }
    }

    // fallback to closest camera configuration
    if (!cam_config)
    {
        for (const auto& c : cam_configs)
        {
            if (!cam_config)
            {
                cam_config = &c;
                continue;
            }

            // compute frame size diff
            int curr_diff  = std::abs(c.width - width) + std::abs(c.height - height);
            int best_diff = std::abs(cam_config->width - width) + std::abs(cam_config->height - height);

            // try to match frame size before framerate
            if (curr_diff < best_diff || (curr_diff == best_diff && c.framerate > cam_config->framerate))
            {
                cam_config = &c;
            }
        }

        RCLCPP_WARN(this->get_logger(), "frame size %dx%d unavailable on %s, using %dx%d instead",
                    width, height, device.c_str(), cam_config->width, cam_config->height);
    }

    // gst pipeline
    std::ostringstream gst_pipeline;
    gst_pipeline << "v4l2src device=" << device << " ! "
                 << fourcc_to_gstcap(cam_config->fourcc)
                 << ",width=" << cam_config->width << ",height=" << cam_config->height
                 << ",framerate=" << static_cast<int>(std::round(cam_config->framerate)) << "/1 ! ";

    // decode if compressed format
    if ((cam_config->fourcc == V4L2_PIX_FMT_MJPEG) || (cam_config->fourcc == V4L2_PIX_FMT_JPEG))
    {
        gst_pipeline << "decodebin ! ";
    }

    // gst pipeline (end)
    gst_pipeline << "videoconvert n-threads=1 ! "
                 << "videoscale ! "
                 << "video/x-raw,format=BGR,width=" << width << ",height=" << height << " ! "
                 << "appsink drop=true max-buffers=1 sync=false";

    // try to open capture
    while (rclcpp::ok() && !cap.open(gst_pipeline.str(), cv::CAP_GSTREAMER))
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    RCLCPP_INFO(this->get_logger(), "capturing %s using: %s", device.c_str(), gst_pipeline.str().c_str());

    return cap.isOpened();
}

void CameraComponent::capture()
{
    while (this->keep_running())
    {
        try
        {
            auto now = this->get_clock()->now();

            // header
            std_msgs::msg::Header header;
            header.stamp = now;
            header.frame_id = "vehicle";

            // grab all frames
            bool cam_front_ready = _cam_front.isOpened() ? _cam_front.grab() : false;
            bool cam_cabin_ready = _cam_cabin.isOpened() ? _cam_cabin.grab() : false;

            // retrieve all frames
            cv::Mat cam_front_mat, cam_cabin_mat;
            if (cam_front_ready) _cam_front.retrieve(cam_front_mat);
            if (cam_cabin_ready) _cam_cabin.retrieve(cam_cabin_mat);

            // check frames
            cam_front_ready = cam_front_ready && !cam_front_mat.empty();
            cam_cabin_ready = cam_cabin_ready && !cam_cabin_mat.empty();

            if (cam_front_ready)
            {
                if (_cam_front_flip)
                {
                    cv::flip(cam_front_mat, cam_front_mat, -1);
                }

                auto img_bridge = cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, cam_front_mat);

                // publish image
                _pub_cam_front.publish(*img_bridge.toImageMsg());
            }

            if (cam_cabin_ready)
            {
                if (_cam_cabin_flip)
                {
                    cv::flip(cam_cabin_mat, cam_cabin_mat, -1);
                }

                auto img_bridge = cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, cam_cabin_mat);

                // publish image
                _pub_cam_cabin.publish(*img_bridge.toImageMsg());
            }

            // frames stamps
            {
                std::lock_guard<std::mutex> lock(_mtx);
                if (cam_front_ready) _cam_front_stamp = now;
                if (cam_cabin_ready) _cam_cabin_stamp = now;
            }

            if (!cam_front_ready && !cam_cabin_ready)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "camera capture error: %s", e.what());
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}

void CameraComponent::serve()
{
    auto status = STATUS_OK;
    auto now = this->get_clock()->now();
    auto cam_front_stamp = now;
    auto cam_cabin_stamp = now;

    {
        std::lock_guard<std::mutex> lock(_mtx);
        cam_front_stamp = _cam_front_stamp;
        cam_cabin_stamp = _cam_cabin_stamp;
    }

    bool cam_front_timeout = (now - cam_front_stamp).seconds() > 0.2;
    bool cam_cabin_timeout = (now - cam_cabin_stamp).seconds() > 0.2;

    if (cam_cabin_timeout)
    {
        status = STATUS_WARNING;
    }

    if (cam_front_timeout)
    {
        status = STATUS_ERROR;
    }

    this->set_status(status);
}