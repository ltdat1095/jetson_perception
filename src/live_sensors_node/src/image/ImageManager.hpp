#ifndef IMAGE_MANAGER_HPP
#define IMAGE_MANAGER_HPP

#include <string>
#include <functional>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <atomic>
#include <iostream>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <nvbufsurface.h>
#include <nvbufsurface.h>
#include <nvbufsurftransform.h>

#include "image/ImageCapture.hpp"
#include "sensor_list/SensorList.hpp"
#include "utility/Utility.hpp"

class ROS2Node;

/**
 * @class ImageManager
 * @brief Manages cameras, publish NvBufferInfo to ROS2
 */
class ImageManager {
public:
    /**
     * @brief Constructor.
     */
    ImageManager(ROS2Node* ros2_node);

    /**
     * @brief Destructor.
     * Stops the pipeline and thread, cleans up resources.
     */
    ~ImageManager();

private:
    std::vector<std::unique_ptr<ImageCapture>> image_captures_;
    std::thread update_sensor_thread_;
    std::vector<SensorInfo> sensor_list_;
    std::atomic<bool> keep_running_;
    void update_sensor_loop();

    void on_image(const std::string& sensor_path, NvBufSurface* surface);
    ROS2Node* ros2_node_;
};

#endif // IMAGE_MANAGER_HPP
