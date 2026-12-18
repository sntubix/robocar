/*
 * MIT License
 * Copyright (c) 2024 University of Luxembourg
 */

#pragma once

extern "C"
{
#include <libavcodec/avcodec.h>
#include <libswscale/swscale.h>
#include <libavutil/imgutils.h>
}

#include <opencv2/opencv.hpp>

namespace robocar::tod
{

class Encoder
{
public:
    Encoder(int width, int height, int fps, int bitrate, std::string codec,
            std::string input_format);

    ~Encoder();

    const std::string& name() const { return _name; }

    void set_bitrate(int bitrate);

    template <typename Fn>
    void encode(int64_t pts, const cv::Mat& frame, Fn&& on_packet, bool force_intra = false)
    {
        if (av_frame_make_writable(_sw_frame) < 0)
        {
            throw std::runtime_error("failed to make frame writable");
        }

        uint8_t* src_data[4] = {};
        int src_linesize[4] = {};
        const AVPixFmtDescriptor* desc = av_pix_fmt_desc_get(_input_format);
        if (desc && (desc->flags & AV_PIX_FMT_FLAG_PLANAR))
        {
            // planar
            if (!frame.isContinuous() || (av_image_fill_arrays(src_data, src_linesize, frame.data,
                                                               _input_format, _width, _height, 1) < 0))
            {
                throw std::runtime_error("invalid planar input frame");
            }
        }
        else
        {
            // packed
            src_data[0] = frame.data;
            src_linesize[0] = static_cast<int>(frame.step);
        }

        sws_scale(_sws_ctx, src_data, src_linesize, 0, _height,
                  _sw_frame->data, _sw_frame->linesize);

        // grab a hardware frame from the pool and upload a software frame to it
        av_frame_unref(_hw_frame);
        if (av_hwframe_get_buffer(_hw_frames_ref, _hw_frame, 0) < 0)
        {
            throw std::runtime_error("failed to get hardware frame from pool");
        }
        if (av_hwframe_transfer_data(_hw_frame, _sw_frame, 0) < 0)
        {
            throw std::runtime_error("failed to upload frame to GPU");
        }

        // send frame to encoder
        _hw_frame->pts = pts;
        if (force_intra)
        {
            _hw_frame->pict_type = AV_PICTURE_TYPE_I;
        }
        int ret = avcodec_send_frame(_ctx, _hw_frame);
        if (ret < 0)
        {
            throw std::runtime_error("error sending frame to encoder");
        }

        // receive packets
        while (ret >= 0)
        {
            ret = avcodec_receive_packet(_ctx, _packet);
            if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF)
            {
                break;
            }
            if (ret < 0)
            {
                throw std::runtime_error("error receiving packet from encoder");
            }

            if (_packet->size > 0)
            {
                on_packet(_packet->pts, _packet->data, _packet->size);
            }

            av_packet_unref(_packet);
        }
    }

private:
    std::string _name = "none";
    const int _width;
    const int _height;
    const AVPixelFormat _input_format;
    const AVCodec* _codec = nullptr;
    AVCodecContext* _ctx = nullptr;
    AVBufferRef* _hw_device_ctx = nullptr;
    AVBufferRef* _hw_frames_ref = nullptr;
    AVFrame* _sw_frame = nullptr;
    AVFrame* _hw_frame = nullptr;
    AVPacket* _packet = nullptr;
    SwsContext* _sws_ctx = nullptr;

    AVPixelFormat parse_pixel_format(std::string format);
};

}