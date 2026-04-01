#include "image/ImageManager.hpp"

#include "image/ImageCapture.hpp"
#include "ros2/ROS2Node.hpp"
#include "sensor_list/SensorList.hpp"

#include <nvbufsurface.h>
#include <rclcpp/rclcpp.hpp>

ImageManager::ImageManager(ROS2Node* ros2_node) : ros2_node_(ros2_node) {
    update_sensor_thread_ = std::thread(&ImageManager::update_sensor_loop, this);
}

ImageManager::~ImageManager() {
    keep_running_ = false;
    if (update_sensor_thread_.joinable()) {
        update_sensor_thread_.join();
    }
}

void ImageManager::update_sensor_loop() {
    while (rclcpp::ok() && keep_running_) {
        auto new_sensor_list = SensorList::instance().get_list();
        if (new_sensor_list != sensor_list_) {
            image_captures_.clear();
            {
                std::lock_guard<std::mutex> lock(publishers_mutex_);
                fd_publishers_.clear();
            }

            sensor_list_ = new_sensor_list;
            for (const auto& sensor : sensor_list_) {
                if (sensor.type != MONO_CAMERA) {
                    continue;
                }

                const std::string path = sensor.sensor_path;
                {
                    std::lock_guard<std::mutex> lock(publishers_mutex_);
                    auto publisher = std::make_shared<ipc::FdPublisher>(path);
                    RCLCPP_INFO(
                        ros2_node_->get_logger(),
                        "FD bridge ready for %s at %s",
                        path.c_str(),
                        publisher->socket_path().c_str());
                    fd_publishers_[path] = std::move(publisher);
                }

                auto capture = std::make_unique<ImageCapture>(path, [this, path](NvBufSurface* surface) {
                    this->on_image(path, surface);
                });
                capture->start();
                image_captures_.push_back(std::move(capture));
            }
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

void ImageManager::on_image(const std::string& sensor_path, NvBufSurface* surface) {
    if (!surface || surface->numFilled == 0) {
        return;
    }

    NvBufSurfaceParams& params = surface->surfaceList[0];
    if (params.bufferDesc < 0) {
        RCLCPP_WARN(
            ros2_node_->get_logger(),
            "NVMM surface has invalid dmabuf fd for topic: %s",
            sensor_path.c_str());
        return;
    }

    std::shared_ptr<ipc::FdPublisher> publisher;
    {
        std::lock_guard<std::mutex> lock(publishers_mutex_);
        auto it = fd_publishers_.find(sensor_path);
        if (it != fd_publishers_.end()) {
            publisher = it->second;
        }
    }

    if (publisher) {
        publisher->send_frame(*surface, params.bufferDesc, ros2_node_->now().nanoseconds());
    }
}
