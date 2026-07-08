#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include <OpenNI.h>

int main(int argc, char **argv) {
    int width = argc > 1 ? std::atoi(argv[1]) : 1280;
    int height = argc > 2 ? std::atoi(argv[2]) : 1024;
    int fps = argc > 3 ? std::atoi(argv[3]) : 30;
    int seconds = argc > 4 ? std::atoi(argv[4]) : 10;

    openni::Status rc = openni::OpenNI::initialize();
    if (rc != openni::STATUS_OK) throw std::runtime_error(openni::OpenNI::getExtendedError());

    openni::Device device;
    rc = device.open(openni::ANY_DEVICE);
    if (rc != openni::STATUS_OK) throw std::runtime_error(openni::OpenNI::getExtendedError());

    openni::VideoStream stream;
    rc = stream.create(device, openni::SENSOR_COLOR);
    if (rc != openni::STATUS_OK) throw std::runtime_error(openni::OpenNI::getExtendedError());

    openni::VideoMode mode;
    mode.setPixelFormat(openni::PIXEL_FORMAT_RGB888);
    mode.setResolution(width, height);
    mode.setFps(fps);
    rc = stream.setVideoMode(mode);
    if (rc != openni::STATUS_OK) throw std::runtime_error(openni::OpenNI::getExtendedError());

    rc = stream.start();
    if (rc != openni::STATUS_OK) throw std::runtime_error(openni::OpenNI::getExtendedError());

    openni::VideoMode actual = stream.getVideoMode();
    std::cout << "actual " << actual.getResolutionX() << "x" << actual.getResolutionY()
              << " fps=" << actual.getFps()
              << " format=" << actual.getPixelFormat() << std::endl;

    openni::VideoFrameRef frame;
    uint64_t frames = 0;
    double min_ms = 1e9;
    double max_ms = 0.0;
    double sum_ms = 0.0;

    using clock = std::chrono::steady_clock;
    auto start = clock::now();
    auto end = start + std::chrono::seconds(seconds);
    while (clock::now() < end) {
        auto t0 = clock::now();
        rc = stream.readFrame(&frame);
        auto t1 = clock::now();
        if (rc != openni::STATUS_OK || !frame.isValid()) {
            std::cerr << "read failed: " << openni::OpenNI::getExtendedError() << std::endl;
            continue;
        }
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        min_ms = std::min(min_ms, ms);
        max_ms = std::max(max_ms, ms);
        sum_ms += ms;
        frames++;
    }

    double elapsed = std::chrono::duration<double>(clock::now() - start).count();
    std::cout << "frames=" << frames
              << " elapsed=" << elapsed
              << " fps=" << (frames / elapsed)
              << " read_ms_avg=" << (frames ? sum_ms / frames : 0.0)
              << " read_ms_min=" << min_ms
              << " read_ms_max=" << max_ms
              << std::endl;

    stream.stop();
    stream.destroy();
    device.close();
    openni::OpenNI::shutdown();
    return 0;
}
