#include "utility/Utility.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <cstring> // for memset
#include <algorithm>
#include <cctype>

std::vector<std::string> Utility::get_device_paths(const std::string& directory, const std::string& type_filter)
{
    std::vector<std::string> paths;
    try {
        if (std::filesystem::exists(directory)) {
            for (const auto& entry : std::filesystem::directory_iterator(directory)) {
                std::string filename = entry.path().filename().string();
                // Check if filename starts with "video" and follows with digits
                if (filename.find(type_filter) == 0 && 
                    filename.length() > type_filter.length() && 
                    std::all_of(filename.begin() + type_filter.length(), filename.end(), ::isdigit)) {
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

std::string Utility::get_device_name(const std::string& device_path)
{
    // Return the filename part of the path, e.g., "video0" from "/dev/video0"
    return std::filesystem::path(device_path).filename().string();
}

int Utility::get_device_index(const std::string& device_path)
{
    const std::string device_name = get_device_name(device_path);
    const std::string prefix = "video";
    if (device_name.rfind(prefix, 0) != 0 || device_name.size() <= prefix.size()) {
        return -1;
    }

    try {
        return std::stoi(device_name.substr(prefix.size()));
    } catch (const std::exception&) {
        return -1;
    }
}
