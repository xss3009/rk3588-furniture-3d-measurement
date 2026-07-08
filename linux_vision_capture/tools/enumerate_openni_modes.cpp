#include <OpenNI.h>

#include <iostream>

static const char* sensor_name(openni::SensorType type)
{
    switch (type)
    {
    case openni::SENSOR_COLOR:
        return "color";
    case openni::SENSOR_DEPTH:
        return "depth";
    default:
        return "other";
    }
}

static const char* pixel_format_name(openni::PixelFormat format)
{
    switch (format)
    {
    case openni::PIXEL_FORMAT_DEPTH_1_MM:
        return "DEPTH_1_MM";
    case openni::PIXEL_FORMAT_DEPTH_100_UM:
        return "DEPTH_100_UM";
    case openni::PIXEL_FORMAT_SHIFT_9_2:
        return "SHIFT_9_2";
    case openni::PIXEL_FORMAT_SHIFT_9_3:
        return "SHIFT_9_3";
    case openni::PIXEL_FORMAT_RGB888:
        return "RGB888";
    case openni::PIXEL_FORMAT_YUV422:
        return "YUV422";
    case openni::PIXEL_FORMAT_GRAY8:
        return "GRAY8";
    case openni::PIXEL_FORMAT_GRAY16:
        return "GRAY16";
    case openni::PIXEL_FORMAT_JPEG:
        return "JPEG";
    default:
        return "UNKNOWN";
    }
}

int main()
{
    if (openni::OpenNI::initialize() != openni::STATUS_OK)
    {
        std::cerr << "OpenNI init failed: " << openni::OpenNI::getExtendedError() << std::endl;
        return 1;
    }

    openni::Array<openni::DeviceInfo> device_infos;
    openni::OpenNI::enumerateDevices(&device_infos);
    std::cout << "devices=" << device_infos.getSize() << std::endl;
    for (int i = 0; i < device_infos.getSize(); ++i)
    {
        const openni::DeviceInfo& info = device_infos[i];
        std::cout << "device[" << i << "] uri=" << info.getUri()
                  << " vendor=" << info.getVendor()
                  << " name=" << info.getName()
                  << " usb=0x" << std::hex << info.getUsbVendorId()
                  << ":0x" << info.getUsbProductId() << std::dec << std::endl;
    }

    openni::Device device;
    if (device.open(openni::ANY_DEVICE) != openni::STATUS_OK)
    {
        std::cerr << "Device open failed: " << openni::OpenNI::getExtendedError() << std::endl;
        openni::OpenNI::shutdown();
        return 2;
    }

    for (openni::SensorType type : {openni::SENSOR_COLOR, openni::SENSOR_DEPTH})
    {
        if (!device.hasSensor(type))
        {
            std::cout << sensor_name(type) << ": not supported" << std::endl;
            continue;
        }

        const openni::SensorInfo* info = device.getSensorInfo(type);
        if (info == nullptr)
        {
            std::cout << sensor_name(type) << ": no sensor info" << std::endl;
            continue;
        }

        std::cout << sensor_name(type) << " modes:" << std::endl;
        const openni::Array<openni::VideoMode>& modes = info->getSupportedVideoModes();
        for (int i = 0; i < modes.getSize(); ++i)
        {
            const openni::VideoMode& mode = modes[i];
            std::cout << "  " << mode.getResolutionX() << "x" << mode.getResolutionY()
                      << " fmt=" << pixel_format_name(mode.getPixelFormat())
                      << "(" << static_cast<int>(mode.getPixelFormat()) << ")"
                      << " fps=" << mode.getFps() << std::endl;
        }
    }

    device.close();
    openni::OpenNI::shutdown();
    return 0;
}
