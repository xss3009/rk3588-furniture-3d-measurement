#define XTION_RGA_MPP_MJPEG_TEST
#include "xtion_rga_mpp_mjpeg.cpp"

#include <cassert>
#include <iostream>

int main() {
    const uint16_t depth[] = {0, 400, 2200, 4000};
    std::vector<uint8_t> rgb = depth_to_rgb888(depth, 4, 1, 4);

    assert(rgb.size() == 12);
    assert(rgb[0] == 0 && rgb[1] == 0 && rgb[2] == 0);

    const bool near_is_warm = rgb[3] > rgb[4] && rgb[4] >= rgb[5];
    const bool mid_is_not_gray = !(rgb[6] == rgb[7] && rgb[7] == rgb[8]);
    const bool far_is_cool = rgb[11] > rgb[9];

    assert(near_is_warm);
    assert(mid_is_not_gray);
    assert(far_is_cool);

    Stats stats;
    stats.depth_state = "read_error";
    stats.depth_available = true;
    stats.depth_read_error_count = 3;
    stats.depth_last_status = 7;
    stats.depth_last_error = "depth readFrame failed status=7";
    const std::string json = status_json(stats);
    assert(json.find("\"depth_state\":\"read_error\"") != std::string::npos);
    assert(json.find("\"depth_available\":true") != std::string::npos);
    assert(json.find("\"depth_read_error_count\":3") != std::string::npos);
    assert(json.find("\"depth_last_status\":7") != std::string::npos);
    assert(json.find("\"depth_last_error\":\"depth readFrame failed status=7\"") != std::string::npos);

    FrameStore frame_store;
    {
        std::lock_guard<std::mutex> lock(frame_store.mutex);
        frame_store.jpeg = {1, 2, 3, 4};
        frame_store.depth_jpeg = {5, 6};
    }

    const auto rgb_first = wait_for_stream_frame(frame_store, false, std::chrono::milliseconds(0));
    const auto rgb_repeat = wait_for_stream_frame(frame_store, false, std::chrono::milliseconds(0));
    const auto depth_first = wait_for_stream_frame(frame_store, true, std::chrono::milliseconds(0));
    assert(rgb_first == std::vector<uint8_t>({1, 2, 3, 4}));
    assert(rgb_repeat == rgb_first);
    assert(depth_first == std::vector<uint8_t>({5, 6}));

    int sockets[2] = {-1, -1};
    assert(::socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
    assert(configure_client_socket(sockets[0], 1500));
    timeval send_timeout{};
    timeval receive_timeout{};
    socklen_t timeout_len = sizeof(timeval);
    assert(::getsockopt(sockets[0], SOL_SOCKET, SO_SNDTIMEO, &send_timeout, &timeout_len) == 0);
    timeout_len = sizeof(timeval);
    assert(::getsockopt(sockets[0], SOL_SOCKET, SO_RCVTIMEO, &receive_timeout, &timeout_len) == 0);
    assert(send_timeout.tv_sec > 0 || send_timeout.tv_usec > 0);
    assert(receive_timeout.tv_sec > 0 || receive_timeout.tv_usec > 0);
    ::close(sockets[0]);
    ::close(sockets[1]);

    std::cout << "depth colormap ok\n";
    return 0;
}
