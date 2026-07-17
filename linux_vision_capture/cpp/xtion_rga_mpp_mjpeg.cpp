#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <OpenNI.h>

extern "C" {
#include <rockchip/mpp_buffer.h>
#include <rockchip/mpp_frame.h>
#include <rockchip/mpp_meta.h>
#include <rockchip/mpp_packet.h>
#include <rockchip/rk_mpi.h>
#include <rockchip/rk_mpi_cmd.h>
#include <rockchip/rk_venc_cfg.h>
#include <rockchip/rk_venc_cmd.h>
}

#include <rga/im2d.h>
#include <rga/rga.h>

namespace {

static std::atomic<bool> g_stop{false};

struct Options {
    int port = 8080;
    int width = 640;
    int height = 480;
    int fps = 30;
    int output_width = 640;
    int output_height = 480;
    int quality = 75;
    bool flip_vertical = false;
    int rotate = 0;
};

struct Stats {
    int source_width = 0;
    int source_height = 0;
    int output_width = 0;
    int output_height = 0;
    double fps = 0.0;
    double source_fps = 0.0;
    double capture_ms = 0.0;
    double encode_ms = 0.0;
    double rga_ms = 0.0;
    uint64_t frame_count = 0;
    uint64_t dropped_frames = 0;
    int depth_source_width = 0;
    int depth_source_height = 0;
    double depth_fps = 0.0;
    double depth_source_fps = 0.0;
    double depth_capture_ms = 0.0;
    double depth_encode_ms = 0.0;
    double depth_rga_ms = 0.0;
    uint64_t depth_frame_count = 0;
    uint64_t depth_dropped_frames = 0;
    uint64_t depth_read_error_count = 0;
    int depth_last_status = openni::STATUS_OK;
    bool depth_available = false;
    std::string depth_state = "initializing";
    std::string depth_last_error;
    std::string backend = "cpp-rga-mpp";
    std::string last_error;
};

struct FrameStore {
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<uint8_t> jpeg;
    std::vector<uint8_t> depth_jpeg;
    uint64_t sequence = 0;
    uint64_t depth_sequence = 0;
    Stats stats;
};

bool configure_client_socket(int fd, int timeout_ms) {
    if (fd < 0 || timeout_ms <= 0) return false;

    timeval timeout{};
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;
    const int send_result = ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    const int receive_result = ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    return send_result == 0 && receive_result == 0;
}

std::vector<uint8_t> wait_for_stream_frame(
    FrameStore &store,
    bool depth,
    std::chrono::milliseconds max_wait) {
    std::unique_lock<std::mutex> lock(store.mutex);
    store.cv.wait_for(lock, max_wait);
    return depth ? store.depth_jpeg : store.jpeg;
}

uint64_t now_us() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

int align_up(int value, int alignment) {
    return (value + alignment - 1) / alignment * alignment;
}

int rga_transform_usage(bool flip_vertical, int rotate) {
    int usage = IM_SYNC;
    if (rotate == 90) usage |= IM_HAL_TRANSFORM_ROT_90;
    else if (rotate == 180) usage |= IM_HAL_TRANSFORM_ROT_180;
    else if (rotate == 270) usage |= IM_HAL_TRANSFORM_ROT_270;
    if (flip_vertical) usage |= IM_HAL_TRANSFORM_FLIP_V;
    return usage;
}

void write_all(int fd, const void *data, size_t len) {
    const uint8_t *ptr = static_cast<const uint8_t *>(data);
    while (len > 0) {
        ssize_t written = ::send(fd, ptr, len, MSG_NOSIGNAL);
        if (written <= 0) {
            throw std::runtime_error("socket write failed");
        }
        ptr += written;
        len -= static_cast<size_t>(written);
    }
}

void write_text(int fd, const std::string &text) {
    write_all(fd, text.data(), text.size());
}

std::string json_escape(const std::string &value) {
    std::ostringstream out;
    for (char ch : value) {
        switch (ch) {
        case '\\': out << "\\\\"; break;
        case '"': out << "\\\""; break;
        case '\n': out << "\\n"; break;
        case '\r': out << "\\r"; break;
        case '\t': out << "\\t"; break;
        default: out << ch; break;
        }
    }
    return out.str();
}

std::string status_json(const Stats &s) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2);
    out << "{";
    out << "\"source_width\":" << s.source_width << ",";
    out << "\"source_height\":" << s.source_height << ",";
    out << "\"output_width\":" << s.output_width << ",";
    out << "\"output_height\":" << s.output_height << ",";
    out << "\"fps\":" << s.fps << ",";
    out << "\"source_fps\":" << s.source_fps << ",";
    out << "\"capture_ms\":" << s.capture_ms << ",";
    out << "\"encode_ms\":" << s.encode_ms << ",";
    out << "\"rga_ms\":" << s.rga_ms << ",";
    out << "\"frame_count\":" << s.frame_count << ",";
    out << "\"dropped_frames\":" << s.dropped_frames << ",";
    out << "\"depth_source_width\":" << s.depth_source_width << ",";
    out << "\"depth_source_height\":" << s.depth_source_height << ",";
    out << "\"depth_fps\":" << s.depth_fps << ",";
    out << "\"depth_source_fps\":" << s.depth_source_fps << ",";
    out << "\"depth_capture_ms\":" << s.depth_capture_ms << ",";
    out << "\"depth_encode_ms\":" << s.depth_encode_ms << ",";
    out << "\"depth_rga_ms\":" << s.depth_rga_ms << ",";
    out << "\"depth_frame_count\":" << s.depth_frame_count << ",";
    out << "\"depth_dropped_frames\":" << s.depth_dropped_frames << ",";
    out << "\"depth_read_error_count\":" << s.depth_read_error_count << ",";
    out << "\"depth_last_status\":" << s.depth_last_status << ",";
    out << "\"depth_available\":" << (s.depth_available ? "true" : "false") << ",";
    out << "\"depth_state\":\"" << json_escape(s.depth_state) << "\",";
    out << "\"depth_last_error\":\"" << json_escape(s.depth_last_error) << "\",";
    out << "\"backend\":\"" << json_escape(s.backend) << "\",";
    out << "\"last_error\":\"" << json_escape(s.last_error) << "\"";
    out << "}\n";
    return out.str();
}

Options parse_args(int argc, char **argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto require_value = [&](const char *name) -> const char * {
            if (i + 1 >= argc) {
                throw std::runtime_error(std::string("missing value for ") + name);
            }
            return argv[++i];
        };
        if (arg == "--port") opt.port = std::stoi(require_value("--port"));
        else if (arg == "--width") opt.width = std::stoi(require_value("--width"));
        else if (arg == "--height") opt.height = std::stoi(require_value("--height"));
        else if (arg == "--fps") opt.fps = std::stoi(require_value("--fps"));
        else if (arg == "--output-width") opt.output_width = std::stoi(require_value("--output-width"));
        else if (arg == "--output-height") opt.output_height = std::stoi(require_value("--output-height"));
        else if (arg == "--quality") opt.quality = std::stoi(require_value("--quality"));
        else if (arg == "--flip-vertical") opt.flip_vertical = true;
        else if (arg == "--rotate") opt.rotate = std::stoi(require_value("--rotate"));
        else if (arg == "--help" || arg == "-h") {
            std::cout
                << "Usage: xtion_rga_mpp_mjpeg [--port 8080] [--width 640] [--height 480]\n"
                << "       [--fps 30] [--output-width 640] [--output-height 480]\n"
                << "       [--quality 75] [--flip-vertical] [--rotate 0|90|180|270]\n";
            std::exit(0);
        } else {
            throw std::runtime_error("unknown argument: " + arg);
        }
    }
    opt.quality = std::max(1, std::min(99, opt.quality));
    if (!(opt.rotate == 0 || opt.rotate == 90 || opt.rotate == 180 || opt.rotate == 270)) {
        throw std::runtime_error("--rotate must be 0, 90, 180, or 270");
    }
    return opt;
}

class MppJpegEncoder {
public:
    MppJpegEncoder(int width, int height, int quality)
        : width_(width), height_(height), hor_stride_(align_up(width, 16)),
          ver_stride_(align_up(height, 16)), quality_(quality) {
        init();
    }

    ~MppJpegEncoder() {
        if (frame_) mpp_frame_deinit(&frame_);
        if (packet_) mpp_packet_deinit(&packet_);
        if (packet_buffer_) mpp_buffer_put(packet_buffer_);
        if (buffer_) mpp_buffer_put(buffer_);
        if (group_) mpp_buffer_group_put(group_);
        if (cfg_) mpp_enc_cfg_deinit(cfg_);
        if (ctx_) mpp_destroy(ctx_);
    }

    void *input_ptr() const {
        return mpp_buffer_get_ptr(buffer_);
    }

    int input_fd() const {
        return mpp_buffer_get_fd(buffer_);
    }

    int hor_stride() const { return hor_stride_; }
    int ver_stride() const { return ver_stride_; }
    size_t buffer_size() const { return buffer_size_; }

    std::vector<uint8_t> encode(double *encode_ms) {
        const uint64_t t0 = now_us();
        mpp_packet_set_pos(packet_, mpp_packet_get_data(packet_));
        mpp_packet_set_length(packet_, 0);

        MppMeta meta = mpp_frame_get_meta(frame_);
        mpp_meta_set_packet(meta, KEY_OUTPUT_PACKET, packet_);

        MPP_RET ret = mpi_->encode_put_frame(ctx_, frame_);
        if (ret != MPP_OK) {
            std::ostringstream msg;
            msg << "mpp encode_put_frame failed ret=" << ret;
            throw std::runtime_error(msg.str());
        }

        MppPacket packet = nullptr;
        ret = mpi_->encode_get_packet(ctx_, &packet);
        if (ret != MPP_OK || !packet) {
            std::ostringstream msg;
            msg << "mpp encode_get_packet failed ret=" << ret << " packet=" << packet;
            throw std::runtime_error(msg.str());
        }
        void *pos = mpp_packet_get_pos(packet);
        size_t len = mpp_packet_get_length(packet);
        if (!pos || len == 0) {
            mpp_packet_deinit(&packet);
            throw std::runtime_error("mpp returned empty jpeg packet");
        }
        std::vector<uint8_t> out(static_cast<uint8_t *>(pos), static_cast<uint8_t *>(pos) + len);
        if (packet != packet_) {
            mpp_packet_deinit(&packet);
        }
        const uint64_t t1 = now_us();
        if (encode_ms) *encode_ms = static_cast<double>(t1 - t0) / 1000.0;
        return out;
    }

private:
    void init() {
        MPP_RET ret = mpp_create(&ctx_, &mpi_);
        if (ret != MPP_OK) throw std::runtime_error("mpp_create failed");

        MppPollType timeout = MPP_POLL_BLOCK;
        ret = mpi_->control(ctx_, MPP_SET_OUTPUT_TIMEOUT, &timeout);
        if (ret != MPP_OK) throw std::runtime_error("MPP_SET_OUTPUT_TIMEOUT failed");

        ret = mpp_init(ctx_, MPP_CTX_ENC, MPP_VIDEO_CodingMJPEG);
        if (ret != MPP_OK) throw std::runtime_error("mpp_init jpeg encoder failed");

        ret = mpp_enc_cfg_init(&cfg_);
        if (ret != MPP_OK) throw std::runtime_error("mpp_enc_cfg_init failed");

        set_cfg("prep:width", width_);
        set_cfg("prep:height", height_);
        set_cfg("prep:hor_stride", hor_stride_);
        set_cfg("prep:ver_stride", ver_stride_);
        set_cfg("prep:format", MPP_FMT_YUV420SP);
        set_cfg("rc:mode", MPP_ENC_RC_MODE_FIXQP);
        set_cfg("rc:fps_in_flex", 0);
        set_cfg("rc:fps_in_num", 30);
        set_cfg("rc:fps_in_denorm", 1);
        set_cfg("rc:fps_out_flex", 0);
        set_cfg("rc:fps_out_num", 30);
        set_cfg("rc:fps_out_denorm", 1);
        set_cfg("jpeg:q_factor", quality_);

        ret = mpi_->control(ctx_, MPP_ENC_SET_CFG, cfg_);
        if (ret != MPP_OK) throw std::runtime_error("MPP_ENC_SET_CFG failed");

        ret = mpp_buffer_group_get_internal(&group_, MPP_BUFFER_TYPE_DRM);
        if (ret != MPP_OK) throw std::runtime_error("mpp_buffer_group_get_internal failed");
        buffer_size_ = static_cast<size_t>(hor_stride_) * static_cast<size_t>(ver_stride_) * 3 / 2;
        ret = mpp_buffer_get(group_, &buffer_, buffer_size_);
        if (ret != MPP_OK) throw std::runtime_error("mpp_buffer_get failed");

        ret = mpp_buffer_get(group_, &packet_buffer_, buffer_size_);
        if (ret != MPP_OK) throw std::runtime_error("mpp_buffer_get packet failed");
        ret = mpp_packet_init_with_buffer(&packet_, packet_buffer_);
        if (ret != MPP_OK) throw std::runtime_error("mpp_packet_init_with_buffer failed");
        mpp_packet_set_length(packet_, 0);

        ret = mpp_frame_init(&frame_);
        if (ret != MPP_OK) throw std::runtime_error("mpp_frame_init failed");
        mpp_frame_set_width(frame_, width_);
        mpp_frame_set_height(frame_, height_);
        mpp_frame_set_hor_stride(frame_, hor_stride_);
        mpp_frame_set_ver_stride(frame_, ver_stride_);
        mpp_frame_set_fmt(frame_, MPP_FMT_YUV420SP);
        mpp_frame_set_buffer(frame_, buffer_);
    }

    void set_cfg(const char *name, int value) {
        MPP_RET ret = mpp_enc_cfg_set_s32(cfg_, name, value);
        if (ret != MPP_OK) {
            throw std::runtime_error(std::string("mpp_enc_cfg_set_s32 failed: ") + name);
        }
    }

    int width_;
    int height_;
    int hor_stride_;
    int ver_stride_;
    int quality_;
    size_t buffer_size_ = 0;
    MppCtx ctx_ = nullptr;
    MppApi *mpi_ = nullptr;
    MppEncCfg cfg_ = nullptr;
    MppBufferGroup group_ = nullptr;
    MppBuffer buffer_ = nullptr;
    MppBuffer packet_buffer_ = nullptr;
    MppPacket packet_ = nullptr;
    MppFrame frame_ = nullptr;
};

void rga_rgb888_to_nv12(const uint8_t *src, int src_w, int src_h, int src_stride_pixels,
                        MppJpegEncoder &encoder, int dst_w, int dst_h,
                        bool flip_vertical, int rotate, double *rga_ms) {
    const uint64_t t0 = now_us();
    (void)flip_vertical;
    (void)rotate;

    rga_buffer_t src_buf = wrapbuffer_virtualaddr(
        const_cast<uint8_t *>(src), src_w, src_h, RK_FORMAT_RGB_888, src_stride_pixels, src_h);
    rga_buffer_t dst_buf = wrapbuffer_fd(
        encoder.input_fd(), dst_w, dst_h, RK_FORMAT_YCbCr_420_SP, encoder.hor_stride(), encoder.ver_stride());

    IM_STATUS status = IM_STATUS_NOERROR;
    if (src_w == dst_w && src_h == dst_h && !flip_vertical && rotate == 0) {
        status = imcvtcolor(src_buf, dst_buf, RK_FORMAT_RGB_888, RK_FORMAT_YCbCr_420_SP);
    } else {
        im_rect src_rect{0, 0, src_w, src_h};
        im_rect dst_rect{0, 0, dst_w, dst_h};
        im_rect empty_rect{0, 0, 0, 0};
        status = improcess(src_buf, dst_buf, {}, src_rect, dst_rect, empty_rect,
                           rga_transform_usage(flip_vertical, rotate));
    }
    if (status != IM_STATUS_SUCCESS && status != IM_STATUS_NOERROR) {
        std::ostringstream msg;
        msg << "RGA failed status=" << status << " " << imStrError(status);
        throw std::runtime_error(msg.str());
    }

    const uint64_t t1 = now_us();
    if (rga_ms) *rga_ms = static_cast<double>(t1 - t0) / 1000.0;
}

std::vector<uint8_t> depth_to_rgb888(const uint16_t *depth, int width, int height, int stride_pixels) {
    constexpr int min_mm = 400;
    constexpr int max_mm = 4000;
    std::vector<uint8_t> rgb(static_cast<size_t>(width) * static_cast<size_t>(height) * 3);
    static const auto lut = [] {
        std::array<std::array<uint8_t, 3>, max_mm + 1> table{};
        auto lerp = [](float a, float b, float t) -> uint8_t {
            return static_cast<uint8_t>(std::max(0.0f, std::min(255.0f, a + (b - a) * t)));
        };
        struct Stop {
            float pos;
            float r;
            float g;
            float b;
        };
        constexpr Stop stops[] = {
            {0.00f, 255.0f, 40.0f, 20.0f},
            {0.25f, 255.0f, 190.0f, 20.0f},
            {0.50f, 65.0f, 220.0f, 80.0f},
            {0.75f, 20.0f, 190.0f, 230.0f},
            {1.00f, 70.0f, 80.0f, 255.0f},
        };
        for (int mm = min_mm; mm <= max_mm; ++mm) {
            float t = static_cast<float>(mm - min_mm) / static_cast<float>(max_mm - min_mm);
            for (size_t i = 1; i < sizeof(stops) / sizeof(stops[0]); ++i) {
                if (t <= stops[i].pos) {
                    const Stop &a = stops[i - 1];
                    const Stop &c = stops[i];
                    const float local = (t - a.pos) / (c.pos - a.pos);
                    table[mm] = {lerp(a.r, c.r, local), lerp(a.g, c.g, local), lerp(a.b, c.b, local)};
                    break;
                }
            }
        }
        for (int mm = 1; mm < min_mm; ++mm) table[mm] = table[min_mm];
        return table;
    }();
    for (int y = 0; y < height; ++y) {
        const uint16_t *row = depth + static_cast<size_t>(y) * static_cast<size_t>(stride_pixels);
        uint8_t *out = rgb.data() + static_cast<size_t>(y) * static_cast<size_t>(width) * 3;
        for (int x = 0; x < width; ++x) {
            uint16_t mm = row[x];
            uint8_t r = 0;
            uint8_t g = 0;
            uint8_t b = 0;
            if (mm > 0) {
                int clipped = mm >= max_mm ? max_mm : static_cast<int>(mm);
                const auto &color = lut[clipped];
                r = color[0];
                g = color[1];
                b = color[2];
            }
            out[x * 3 + 0] = r;
            out[x * 3 + 1] = g;
            out[x * 3 + 2] = b;
        }
    }
    return rgb;
}

class OpenNiCamera {
public:
    enum class DepthReadResult {
        Frame,
        NotReady,
        Error,
        Unavailable,
    };

    explicit OpenNiCamera(const Options &opt) : opt_(opt) {
        open();
    }

    ~OpenNiCamera() {
        try {
            color_stream_.stop();
            color_stream_.destroy();
            if (depth_started_) depth_stream_.stop();
            if (depth_created_) depth_stream_.destroy();
            device_.close();
            openni::OpenNI::shutdown();
        } catch (...) {
        }
    }

    bool read_color(openni::VideoFrameRef &frame) {
        return color_stream_.readFrame(&frame) == openni::STATUS_OK && frame.isValid();
    }

    DepthReadResult read_depth_nonblocking(
        openni::VideoFrameRef &frame, openni::Status &status, std::string &error) {
        if (!depth_started_) {
            status = depth_status_;
            error = depth_error_;
            return DepthReadResult::Unavailable;
        }

        openni::VideoStream *streams[] = {&depth_stream_};
        int changed_index = -1;
        status = openni::OpenNI::waitForAnyStream(streams, 1, &changed_index, 0);
        if (status == openni::STATUS_TIME_OUT) {
            error.clear();
            return DepthReadResult::NotReady;
        }
        if (status != openni::STATUS_OK || changed_index != 0) {
            error = status_error("depth waitForAnyStream", status);
            return DepthReadResult::Error;
        }

        status = depth_stream_.readFrame(&frame);
        if (status != openni::STATUS_OK) {
            error = status_error("depth readFrame", status);
            return DepthReadResult::Error;
        }
        if (!frame.isValid()) {
            error = "depth readFrame returned an invalid frame";
            return DepthReadResult::Error;
        }
        error.clear();
        return DepthReadResult::Frame;
    }

    openni::VideoMode color_mode() const {
        return color_stream_.getVideoMode();
    }

    openni::VideoMode depth_mode() const {
        return depth_stream_.getVideoMode();
    }

    bool depth_available() const {
        return depth_started_;
    }

    openni::Status depth_status() const {
        return depth_status_;
    }

    const std::string &depth_error() const {
        return depth_error_;
    }

private:
    static std::string status_error(const char *operation, openni::Status status) {
        std::ostringstream msg;
        msg << operation << " failed status=" << static_cast<int>(status);
        const char *detail = openni::OpenNI::getExtendedError();
        if (detail && *detail) msg << ": " << detail;
        return msg.str();
    }

    void open() {
        openni::Status rc = openni::OpenNI::initialize();
        if (rc != openni::STATUS_OK) {
            throw std::runtime_error(openni::OpenNI::getExtendedError());
        }
        rc = device_.open(openni::ANY_DEVICE);
        if (rc != openni::STATUS_OK) {
            throw std::runtime_error(openni::OpenNI::getExtendedError());
        }
        rc = color_stream_.create(device_, openni::SENSOR_COLOR);
        if (rc != openni::STATUS_OK) {
            throw std::runtime_error(openni::OpenNI::getExtendedError());
        }
        openni::VideoMode color_mode;
        color_mode.setPixelFormat(openni::PIXEL_FORMAT_RGB888);
        color_mode.setResolution(opt_.width, opt_.height);
        color_mode.setFps(opt_.fps);
        rc = color_stream_.setVideoMode(color_mode);
        if (rc != openni::STATUS_OK) {
            throw std::runtime_error(openni::OpenNI::getExtendedError());
        }

        rc = color_stream_.start();
        if (rc != openni::STATUS_OK) {
            throw std::runtime_error(openni::OpenNI::getExtendedError());
        }
        try_open_depth();

        openni::VideoMode actual = color_stream_.getVideoMode();
        std::cout << "openni: color mode "
                  << actual.getResolutionX() << "x" << actual.getResolutionY()
                  << " fps=" << actual.getFps()
                  << " format=" << actual.getPixelFormat()
                  << std::endl;
        if (depth_started_) {
            actual = depth_stream_.getVideoMode();
            std::cout << "openni: depth mode "
                      << actual.getResolutionX() << "x" << actual.getResolutionY()
                      << " fps=" << actual.getFps()
                      << " format=" << actual.getPixelFormat()
                      << std::endl;
        } else {
            std::cerr << "openni: depth unavailable: " << depth_error_ << std::endl;
        }
    }

    void try_open_depth() {
        depth_status_ = depth_stream_.create(device_, openni::SENSOR_DEPTH);
        if (depth_status_ != openni::STATUS_OK) {
            depth_error_ = status_error("depth create", depth_status_);
            return;
        }
        depth_created_ = true;

        openni::VideoMode mode;
        mode.setPixelFormat(openni::PIXEL_FORMAT_DEPTH_1_MM);
        mode.setResolution(640, 480);
        mode.setFps(30);
        depth_status_ = depth_stream_.setVideoMode(mode);
        if (depth_status_ != openni::STATUS_OK) {
            depth_error_ = status_error("depth setVideoMode", depth_status_);
            depth_stream_.destroy();
            depth_created_ = false;
            return;
        }

        depth_status_ = depth_stream_.start();
        if (depth_status_ != openni::STATUS_OK) {
            depth_error_ = status_error("depth start", depth_status_);
            depth_stream_.destroy();
            depth_created_ = false;
            return;
        }
        depth_started_ = true;
        depth_error_.clear();
    }

    Options opt_;
    openni::Device device_;
    openni::VideoStream color_stream_;
    openni::VideoStream depth_stream_;
    bool depth_created_ = false;
    bool depth_started_ = false;
    openni::Status depth_status_ = openni::STATUS_ERROR;
    std::string depth_error_;
};

void capture_loop(const Options &opt, FrameStore &store) {
    while (!g_stop.load()) {
        try {
            OpenNiCamera camera(opt);
            openni::VideoMode actual_mode = camera.color_mode();
            MppJpegEncoder encoder(opt.output_width, opt.output_height, opt.quality);
            int depth_width = 0;
            int depth_height = 0;
            int depth_fps = 0;
            std::unique_ptr<MppJpegEncoder> depth_encoder;
            std::string depth_setup_error = camera.depth_error();
            if (camera.depth_available()) {
                const openni::VideoMode actual_depth_mode = camera.depth_mode();
                depth_width = actual_depth_mode.getResolutionX();
                depth_height = actual_depth_mode.getResolutionY();
                depth_fps = actual_depth_mode.getFps();
                const int depth_quality = std::max(35, std::min(opt.quality, 55));
                try {
                    depth_encoder = std::make_unique<MppJpegEncoder>(depth_width, depth_height, depth_quality);
                } catch (const std::exception &e) {
                    depth_setup_error = std::string("depth encoder init failed: ") + e.what();
                }
            }
            uint64_t last_report_us = now_us();
            uint64_t frames_since_report = 0;
            uint64_t depth_frames_since_report = 0;

            {
                std::lock_guard<std::mutex> lock(store.mutex);
                store.stats.source_width = actual_mode.getResolutionX();
                store.stats.source_height = actual_mode.getResolutionY();
                store.stats.source_fps = actual_mode.getFps();
                store.stats.output_width = opt.output_width;
                store.stats.output_height = opt.output_height;
                store.stats.depth_source_width = depth_width;
                store.stats.depth_source_height = depth_height;
                store.stats.depth_source_fps = depth_fps;
                store.stats.depth_available = depth_encoder != nullptr;
                store.stats.depth_state = depth_encoder ? "waiting" : "unavailable";
                store.stats.depth_last_status = static_cast<int>(camera.depth_status());
                store.stats.depth_last_error = depth_setup_error;
                store.stats.backend = "cpp-rga-mpp";
                store.stats.last_error.clear();
            }

            openni::VideoFrameRef frame;
            openni::VideoFrameRef depth_frame;
            while (!g_stop.load()) {
                const uint64_t capture_t0 = now_us();
                if (!camera.read_color(frame)) {
                    std::lock_guard<std::mutex> lock(store.mutex);
                    store.stats.dropped_frames++;
                    continue;
                }
                const uint64_t capture_t1 = now_us();
                if (frame.getWidth() != opt.width || frame.getHeight() != opt.height) {
                    std::ostringstream msg;
                    msg << "unexpected frame size " << frame.getWidth() << "x" << frame.getHeight();
                    throw std::runtime_error(msg.str());
                }

                double rga_ms = 0.0;
                double encode_ms = 0.0;
                const auto *rgb = static_cast<const uint8_t *>(frame.getData());
                rga_rgb888_to_nv12(rgb, frame.getWidth(), frame.getHeight(), frame.getStrideInBytes() / 3,
                                   encoder, opt.output_width, opt.output_height,
                                   opt.flip_vertical, opt.rotate, &rga_ms);
                std::vector<uint8_t> jpeg = encoder.encode(&encode_ms);

                {
                    std::lock_guard<std::mutex> lock(store.mutex);
                    store.jpeg = std::move(jpeg);
                    store.sequence++;
                    store.stats.frame_count++;
                    store.stats.capture_ms = static_cast<double>(capture_t1 - capture_t0) / 1000.0;
                    store.stats.rga_ms = rga_ms;
                    store.stats.encode_ms = encode_ms;
                    store.stats.last_error.clear();
                }
                store.cv.notify_all();

                if (depth_encoder) {
                    const uint64_t depth_capture_t0 = now_us();
                    openni::Status depth_status = openni::STATUS_OK;
                    std::string depth_error;
                    OpenNiCamera::DepthReadResult depth_result =
                        camera.read_depth_nonblocking(depth_frame, depth_status, depth_error);
                    if (depth_result == OpenNiCamera::DepthReadResult::Frame) {
                        try {
                            const uint64_t depth_capture_t1 = now_us();
                            const auto *depth = static_cast<const uint16_t *>(depth_frame.getData());
                            const int depth_stride_pixels =
                                depth_frame.getStrideInBytes() / static_cast<int>(sizeof(uint16_t));
                            std::vector<uint8_t> depth_rgb = depth_to_rgb888(
                                depth, depth_frame.getWidth(), depth_frame.getHeight(), depth_stride_pixels);
                            double depth_rga_ms = 0.0;
                            double depth_encode_ms = 0.0;
                            rga_rgb888_to_nv12(
                                depth_rgb.data(), depth_frame.getWidth(), depth_frame.getHeight(), depth_frame.getWidth(),
                                *depth_encoder, depth_width, depth_height,
                                false, 0, &depth_rga_ms);
                            std::vector<uint8_t> depth_jpeg = depth_encoder->encode(&depth_encode_ms);
                            {
                                std::lock_guard<std::mutex> lock(store.mutex);
                                store.depth_jpeg = std::move(depth_jpeg);
                                store.depth_sequence++;
                                store.stats.depth_frame_count++;
                                store.stats.depth_capture_ms =
                                    static_cast<double>(depth_capture_t1 - depth_capture_t0) / 1000.0;
                                store.stats.depth_rga_ms = depth_rga_ms;
                                store.stats.depth_encode_ms = depth_encode_ms;
                                store.stats.depth_state = "streaming";
                                store.stats.depth_last_status = static_cast<int>(depth_status);
                                store.stats.depth_last_error.clear();
                            }
                            store.cv.notify_all();
                            depth_frames_since_report++;
                        } catch (const std::exception &e) {
                            std::lock_guard<std::mutex> lock(store.mutex);
                            store.stats.depth_dropped_frames++;
                            store.stats.depth_state = "processing_error";
                            store.stats.depth_last_error = std::string("depth processing failed: ") + e.what();
                        }
                    } else if (depth_result == OpenNiCamera::DepthReadResult::Error) {
                        std::lock_guard<std::mutex> lock(store.mutex);
                        store.stats.depth_dropped_frames++;
                        store.stats.depth_read_error_count++;
                        store.stats.depth_state = "read_error";
                        store.stats.depth_last_status = static_cast<int>(depth_status);
                        store.stats.depth_last_error = depth_error;
                    }
                }

                frames_since_report++;
                const uint64_t now = now_us();
                if (now - last_report_us >= 1000000) {
                    double fps = static_cast<double>(frames_since_report) * 1000000.0 / static_cast<double>(now - last_report_us);
                    double depth_fps = static_cast<double>(depth_frames_since_report) * 1000000.0 / static_cast<double>(now - last_report_us);
                    {
                        std::lock_guard<std::mutex> lock(store.mutex);
                        store.stats.fps = fps;
                        store.stats.depth_fps = depth_fps;
                    }
                    frames_since_report = 0;
                    depth_frames_since_report = 0;
                    last_report_us = now;
                    std::cout << "rga-mpp: fps=" << fps
                              << " depth_fps=" << depth_fps
                              << " capture_ms=" << store.stats.capture_ms
                              << " rga_ms=" << rga_ms
                              << " enc_ms=" << encode_ms
                              << " size=" << opt.output_width << "x" << opt.output_height
                              << std::endl;
                }
            }
        } catch (const std::exception &e) {
            {
                std::lock_guard<std::mutex> lock(store.mutex);
                store.stats.last_error = e.what();
                store.stats.dropped_frames++;
                store.stats.depth_dropped_frames++;
            }
            store.cv.notify_all();
            std::cerr << "capture error: " << e.what() << std::endl;
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
    }
}

std::string request_path(const std::string &request) {
    size_t first_space = request.find(' ');
    if (first_space == std::string::npos) return "/";
    size_t second_space = request.find(' ', first_space + 1);
    if (second_space == std::string::npos) return "/";
    return request.substr(first_space + 1, second_space - first_space - 1);
}

void handle_client(int client_fd, FrameStore &store) {
    char buffer[2048];
    ssize_t n = ::recv(client_fd, buffer, sizeof(buffer) - 1, 0);
    if (n <= 0) return;
    buffer[n] = '\0';
    std::string req(buffer);
    std::string path = request_path(req);

    if (path == "/" || path == "/index.html") {
        std::string body =
            "<!doctype html><html><head><meta charset='utf-8'><title>Xtion RGA MPP</title></head>"
            "<body style='margin:0;background:#111;display:grid;place-items:center;height:100vh'>"
            "<img src='/stream.mjpg' style='max-width:100%;max-height:100%;object-fit:contain'>"
            "</body></html>";
        std::ostringstream hdr;
        hdr << "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: "
            << body.size() << "\r\nConnection: close\r\n\r\n";
        write_text(client_fd, hdr.str());
        write_text(client_fd, body);
        return;
    }

    if (path == "/status.json") {
        Stats stats;
        {
            std::lock_guard<std::mutex> lock(store.mutex);
            stats = store.stats;
        }
        std::string body = status_json(stats);
        std::ostringstream hdr;
        hdr << "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nCache-Control: no-store\r\n"
            << "Content-Length: " << body.size() << "\r\nConnection: close\r\n\r\n";
        write_text(client_fd, hdr.str());
        write_text(client_fd, body);
        return;
    }

    if (path == "/snapshot.jpg") {
        std::vector<uint8_t> jpeg;
        {
            std::unique_lock<std::mutex> lock(store.mutex);
            if (store.jpeg.empty()) {
                store.cv.wait_for(lock, std::chrono::seconds(2), [&] { return !store.jpeg.empty() || g_stop.load(); });
            }
            jpeg = store.jpeg;
        }
        if (jpeg.empty()) {
            write_text(client_fd, "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
            return;
        }
        std::ostringstream hdr;
        hdr << "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nCache-Control: no-store\r\n"
            << "Content-Length: " << jpeg.size() << "\r\nConnection: close\r\n\r\n";
        write_text(client_fd, hdr.str());
        write_all(client_fd, jpeg.data(), jpeg.size());
        return;
    }

    if (path == "/depth.jpg") {
        std::vector<uint8_t> jpeg;
        {
            std::unique_lock<std::mutex> lock(store.mutex);
            if (store.depth_jpeg.empty()) {
                store.cv.wait_for(lock, std::chrono::seconds(2), [&] { return !store.depth_jpeg.empty() || g_stop.load(); });
            }
            jpeg = store.depth_jpeg;
        }
        if (jpeg.empty()) {
            write_text(client_fd, "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
            return;
        }
        std::ostringstream hdr;
        hdr << "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nCache-Control: no-store\r\n"
            << "Content-Length: " << jpeg.size() << "\r\nConnection: close\r\n\r\n";
        write_text(client_fd, hdr.str());
        write_all(client_fd, jpeg.data(), jpeg.size());
        return;
    }

    if (path == "/stream.mjpg") {
        write_text(client_fd,
                   "HTTP/1.1 200 OK\r\n"
                   "Cache-Control: no-cache, no-store, must-revalidate\r\n"
                   "Pragma: no-cache\r\n"
                   "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                   "Connection: close\r\n\r\n");
        while (!g_stop.load()) {
            std::vector<uint8_t> jpeg = wait_for_stream_frame(store, false, std::chrono::milliseconds(100));
            if (g_stop.load()) break;
            if (jpeg.empty()) continue;
            std::ostringstream part;
            part << "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " << jpeg.size() << "\r\n\r\n";
            write_text(client_fd, part.str());
            write_all(client_fd, jpeg.data(), jpeg.size());
            write_text(client_fd, "\r\n");
        }
        return;
    }

    if (path == "/depth.mjpg") {
        write_text(client_fd,
                   "HTTP/1.1 200 OK\r\n"
                   "Cache-Control: no-cache, no-store, must-revalidate\r\n"
                   "Pragma: no-cache\r\n"
                   "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                   "Connection: close\r\n\r\n");
        while (!g_stop.load()) {
            std::vector<uint8_t> jpeg = wait_for_stream_frame(store, true, std::chrono::milliseconds(100));
            if (g_stop.load()) break;
            if (jpeg.empty()) continue;
            std::ostringstream part;
            part << "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " << jpeg.size() << "\r\n\r\n";
            write_text(client_fd, part.str());
            write_all(client_fd, jpeg.data(), jpeg.size());
            write_text(client_fd, "\r\n");
        }
        return;
    }

    write_text(client_fd, "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
}

void http_loop(const Options &opt, FrameStore &store) {
    int server_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0) throw std::runtime_error("socket failed");
    int yes = 1;
    ::setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(opt.port));
    if (::bind(server_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
        ::close(server_fd);
        throw std::runtime_error("bind failed");
    }
    if (::listen(server_fd, 16) < 0) {
        ::close(server_fd);
        throw std::runtime_error("listen failed");
    }

    std::cout << "http: listening on 0.0.0.0:" << opt.port << std::endl;
    while (!g_stop.load()) {
        sockaddr_in client_addr{};
        socklen_t len = sizeof(client_addr);
        int client_fd = ::accept(server_fd, reinterpret_cast<sockaddr *>(&client_addr), &len);
        if (client_fd < 0) {
            if (g_stop.load()) break;
            continue;
        }
        if (!configure_client_socket(client_fd, 2000)) {
            ::close(client_fd);
            continue;
        }
        std::thread([client_fd, &store] {
            try {
                handle_client(client_fd, store);
            } catch (...) {
            }
            ::close(client_fd);
        }).detach();
    }
    ::close(server_fd);
}

void on_signal(int) {
    g_stop.store(true);
}

} // namespace

#ifndef XTION_RGA_MPP_MJPEG_TEST
int main(int argc, char **argv) {
    std::thread capture;
    try {
        Options opt = parse_args(argc, argv);
        signal(SIGINT, on_signal);
        signal(SIGTERM, on_signal);
        signal(SIGPIPE, SIG_IGN);

        FrameStore store;
        store.stats.source_width = opt.width;
        store.stats.source_height = opt.height;
        store.stats.output_width = opt.output_width;
        store.stats.output_height = opt.output_height;

        capture = std::thread([&] { capture_loop(opt, store); });
        http_loop(opt, store);
        g_stop.store(true);
        store.cv.notify_all();
        if (capture.joinable()) capture.join();
    } catch (const std::exception &e) {
        g_stop.store(true);
        std::cerr << "fatal: " << e.what() << std::endl;
        if (capture.joinable()) capture.join();
        return 1;
    }
    return 0;
}
#endif
