#ifndef SENSOR_LIST_HPP
#define SENSOR_LIST_HPP

#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <filesystem>

enum SensorType {
    MONO_CAMERA,
    STEREO_CAMERA,
    LiDAR,
    RADAR,
    IMU,
    GPS,
    UNKNOWN
};

struct SensorInfo {
    std::string sensor_path;
    SensorType type;

    bool operator==(const SensorInfo& other) const {
        return sensor_path == other.sensor_path && type == other.type;
    }
};

class SensorList
{
public:
    static SensorList& instance();
    SensorList(const SensorList&) = delete;
    SensorList& operator=(const SensorList&) = delete;

    void start_scan();
    void stop_scan();
    std::vector<SensorInfo> get_list();

private:
    SensorList();
    ~SensorList();

    void scan_loop();

    std::thread scan_thread_;
    std::atomic<bool> keep_running_;
    std::mutex mutex_;
    std::vector<SensorInfo> cached_list_;
};

#endif // SENSOR_LIST_HPP
