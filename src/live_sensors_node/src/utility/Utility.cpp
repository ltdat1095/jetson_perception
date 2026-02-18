#include "utility/Utility.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <cstring> // for memset

std::vector<std::string> Utility::get_device_paths(const std::string& directory, const std::string& type_filter)
{
    std::vector<std::string> paths;
    try {
        if (std::filesystem::exists(directory)) {
            for (const auto& entry : std::filesystem::directory_iterator(directory)) {
                std::string filename = entry.path().filename().string();
                if (filename.find(type_filter) != std::string::npos) {
                    paths.push_back(entry.path().string()); // Return full path for opening device!
                }
            }
        }
    } catch (const std::filesystem::filesystem_error &e) {
        std::cerr << "Filesystem error in Utility: " << e.what() << std::endl;
    }
    return paths;
}

struct v4l2_format Utility::get_image_format(const std::string& device_path)
{
    struct v4l2_format fmt;
    std::memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

    int fd = open(device_path.c_str(), O_RDWR);
    if (fd < 0) {
        std::cerr << "Failed to open device: " << device_path << std::endl;
        return fmt;
    }

    if (ioctl(fd, VIDIOC_G_FMT, &fmt) < 0) {
        std::cerr << "Failed to get format for device: " << device_path << std::endl;
    }

    close(fd);
    return fmt;
}
