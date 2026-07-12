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

    std::cout << "depth colormap ok\n";
    return 0;
}
