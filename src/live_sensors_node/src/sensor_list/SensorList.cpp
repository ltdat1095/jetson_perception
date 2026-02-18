#include "sensor_list/SensorList.hpp"
#include "utility/Utility.hpp"
#include <iostream>
#include <chrono>
#include <rclcpp/rclcpp.hpp>

#define CAMERA_LIST_DIR "/dev/v4l/by-path"

SensorList& SensorList::instance()
{
    static SensorList instance;
    return instance;
}

SensorList::SensorList() : keep_running_(false)
{
}

SensorList::~SensorList()
{
    stop_scan();
}

void SensorList::start_scan()
{
    if (!keep_running_) {
        keep_running_ = true;
        scan_thread_ = std::thread(&SensorList::scan_loop, this);
    }
}

void SensorList::stop_scan()
{
    if (keep_running_) {
        keep_running_ = false;
        if (scan_thread_.joinable()) {
            scan_thread_.join();
        }
    }
}

std::vector<SensorInfo> SensorList::get_list()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return cached_list_;
}

void SensorList::scan_loop()
{
    while (rclcpp::ok() && keep_running_) {
        /* Scan camera list */
        std::vector<std::string> temp_sensor_list;
        temp_sensor_list = Utility::get_device_paths(CAMERA_LIST_DIR, "video");
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cached_list_.clear();
            for (const auto& sensor_name : temp_sensor_list) {
                SensorInfo info;
                info.sensor_path = sensor_name;
                info.type = MONO_CAMERA;
                cached_list_.push_back(info);
            }
        }
        /* TODO: Scan other sensor types */
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
}
