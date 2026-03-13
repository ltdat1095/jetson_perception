#ifndef IMAGE_MANAGER_HPP
#define IMAGE_MANAGER_HPP

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <nvbufsurface.h>
#include <nvbufsurftransform.h>

#include "image/ImageCapture.hpp"
#include "ipc/FdPublisher.hpp"
#include "sensor_list/SensorList.hpp"
#include "utility/Utility.hpp"

class ROS2Node;

class ImageManager {
public:
    ImageManager(ROS2Node* ros2_node);
    ~ImageManager();

private:
    std::vector<std::unique_ptr<ImageCapture>> image_captures_;
    std::unordered_map<std::string, std::shared_ptr<ipc::FdPublisher>> fd_publishers_;
    std::thread update_sensor_thread_;
    std::vector<SensorInfo> sensor_list_;
    std::atomic<bool> keep_running_{true};
    std::mutex publishers_mutex_;

    void update_sensor_loop();
    void on_image(const std::string& sensor_path, NvBufSurface* surface);

    ROS2Node* ros2_node_;
};

#endif // IMAGE_MANAGER_HPP
