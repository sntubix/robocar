#include "robocar/tod/encoder.hpp"

extern "C"
{
#include <libavutil/hwcontext.h>
#include <libavutil/opt.h>
#include <libavutil/log.h>
}

using namespace robocar::tod;

namespace
{
    struct Candidate {
        const char* name;
        AVHWDeviceType dev;
        AVPixelFormat pix_fmt;
    };
}

Encoder::Encoder(int width, int height, int fps, int bitrate, std::string codec,
                 std::string input_format)
    : _width(width), _height(height), _input_format(parse_pixel_format(input_format))
{
    av_log_set_level(AV_LOG_ERROR);

    std::vector<Candidate> candidates = {};
    if (codec == "av1")
    {
        candidates = {
            {"av1_nvenc", AV_HWDEVICE_TYPE_CUDA, AV_PIX_FMT_CUDA},
            {"av1_qsv", AV_HWDEVICE_TYPE_QSV, AV_PIX_FMT_QSV}
        };
    }
    if (codec == "h264")
    {
        candidates = {
            {"h264_nvenc", AV_HWDEVICE_TYPE_CUDA, AV_PIX_FMT_CUDA},
            {"h264_qsv", AV_HWDEVICE_TYPE_QSV, AV_PIX_FMT_QSV}
        };
    }

    // find available encoder
    Candidate encoder = {"none", AV_HWDEVICE_TYPE_NONE, AV_PIX_FMT_NONE};
    for (const Candidate& candidate : candidates)
    {
        _codec = avcodec_find_encoder_by_name(candidate.name);
        if (!_codec)
        {
            continue;
        }

        _ctx = avcodec_alloc_context3(_codec);
        if (!_ctx)
        {
            continue;
        }

        if (av_hwdevice_ctx_create(&_hw_device_ctx, candidate.dev, nullptr, nullptr, 0) < 0)
        {
            avcodec_free_context(&_ctx);
            continue;
        }
        else
        {
            encoder = candidate;
            break;
        }
    }
    if (encoder.dev == AV_HWDEVICE_TYPE_NONE)
    {
        throw std::runtime_error("no suitable hardware encoder found");
    }
    _name = encoder.name;

    // allocate hardware frames context
    _hw_frames_ref = av_hwframe_ctx_alloc(_hw_device_ctx);
    if (!_hw_frames_ref)
    {
        throw std::runtime_error("failed to allocate hardware frames context");
    }
    // init hardware frames context
    auto* frames_ctx = reinterpret_cast<AVHWFramesContext*>(_hw_frames_ref->data);
    frames_ctx->format = encoder.pix_fmt;
    frames_ctx->sw_format = AV_PIX_FMT_NV12;
    frames_ctx->width = _width;
    frames_ctx->height = _height;
    frames_ctx->initial_pool_size = 0; // dynamic pool size
    if (av_hwframe_ctx_init(_hw_frames_ref) < 0)
    {
        throw std::runtime_error("failed to init hardware frames context");
    }

    // init context
    _ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
    _ctx->width = _width;
    _ctx->height = _height;
    _ctx->time_base = AVRational{1, fps};
    _ctx->framerate = AVRational{fps, 1};
    _ctx->gop_size = fps / 2;
    _ctx->max_b_frames = 0;
    _ctx->pix_fmt = encoder.pix_fmt;
    _ctx->bit_rate = static_cast<int64_t>(bitrate) * 1000;
    _ctx->hw_frames_ctx = av_buffer_ref(_hw_frames_ref);
    if (!_ctx->hw_frames_ctx)
    {
        throw std::runtime_error("failed to init context");
    }

    // NVENC low latency tune
    if (encoder.dev == AV_HWDEVICE_TYPE_CUDA)
    {
        av_opt_set(_ctx->priv_data, "preset", "p1", 0);
        av_opt_set(_ctx->priv_data, "tune", "ull", 0);
        av_opt_set(_ctx->priv_data, "rc", "cbr", 0);
        av_opt_set_int(_ctx->priv_data, "zerolatency", 1, 0);
        av_opt_set_int(_ctx->priv_data, "delay", 0, 0);
    }
    // QSV low latency tune
    if (encoder.dev == AV_HWDEVICE_TYPE_QSV)
    {
        av_opt_set(_ctx->priv_data, "preset", "veryfast", 0);
        av_opt_set_int(_ctx->priv_data, "async_depth", 1, 0);
        av_opt_set(_ctx->priv_data, "low_power", "1", 0);
    }

    // open codec
    if (avcodec_open2(_ctx, _codec, nullptr) < 0)
    {
        throw std::runtime_error("failed to open codec");
    }
    // check delay
    if (_ctx->delay > 0)
    {
        throw std::runtime_error("delay is greater than 0");
    }

    // allocate software frame
    _sw_frame = av_frame_alloc();
    _sw_frame->format = AV_PIX_FMT_NV12;
    _sw_frame->width = _width;
    _sw_frame->height = _height;
    if (av_frame_get_buffer(_sw_frame, 0) < 0)
    {
        throw std::runtime_error("failed to allocate software frame buffer");
    }

    _hw_frame = av_frame_alloc();
    _packet = av_packet_alloc();

    // init NV12 converter
    if (!sws_isSupportedInput(_input_format))
    {
        throw std::runtime_error("unsupported input pixel format");
    }
    _sws_ctx = sws_getContext(_width, _height, _input_format,
                              _width, _height, AV_PIX_FMT_NV12,
                              SWS_BILINEAR, nullptr, nullptr, nullptr);
    if (!_sws_ctx)
    {
        throw std::runtime_error("failed to create sws context");
    }
}

Encoder::~Encoder()
{
    if (_sws_ctx)
    {
        sws_freeContext(_sws_ctx);
    }
    if (_packet)
    {
        av_packet_free(&_packet);
    }
    if (_hw_frame)
    {
        av_frame_free(&_hw_frame);
    }
    if (_sw_frame)
    {
        av_frame_free(&_sw_frame);
    }
    if (_hw_frames_ref)
    {
        av_buffer_unref(&_hw_frames_ref);
    }
    if (_hw_device_ctx)
    {
        av_buffer_unref(&_hw_device_ctx);
    }
    if (_ctx)
    {
        avcodec_free_context(&_ctx);
    }
}

void Encoder::set_bitrate(int bitrate)
{
    _ctx->bit_rate = static_cast<int64_t>(bitrate) * 1000;
}

AVPixelFormat Encoder::parse_pixel_format(std::string format)
{
    // convert to lowercase
    std::transform(format.begin(), format.end(), format.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    static const std::unordered_map<std::string, AVPixelFormat> formats = {
        {"bgr24", AV_PIX_FMT_BGR24},
        {"bgr", AV_PIX_FMT_BGR24},
        {"rgb24", AV_PIX_FMT_RGB24},
        {"rgb", AV_PIX_FMT_RGB24},
        {"bgra", AV_PIX_FMT_BGRA},
        {"rgba", AV_PIX_FMT_RGBA},
        {"nv12", AV_PIX_FMT_NV12},
        {"yuv420p", AV_PIX_FMT_YUV420P},
        {"i420", AV_PIX_FMT_YUV420P},
    };

    auto it = formats.find(format);
    if (it == formats.end())
    {
        throw std::invalid_argument("unsupported input pixel format: " + format);
    }
    return it->second;
}