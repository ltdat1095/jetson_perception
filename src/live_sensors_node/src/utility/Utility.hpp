#ifndef UTILITY_HPP
#define UTILITY_HPP

#include <string>
#include <vector>
#include <filesystem>
#include <iostream>

#include <linux/videodev2.h>

class Utility
{
public:
    static std::vector<std::string> get_device_paths(const std::string& directory, const std::string& type_filter);
    static struct v4l2_format get_image_format(const std::string& device_path);
    static std::string get_device_name(const std::string& device_path);
    static int get_device_index(const std::string& device_path);
};

#endif // UTILITY_HPP
