#include "image/ImageManager.hpp"
#include "image/ImageCapture.hpp"
#include "sensor_list/SensorList.hpp"
#include "perception_interfaces/msg/mono_camera_buffer.hpp"
#include "ros2/ROS2Node.hpp"
#include <rclcpp/rclcpp.hpp>

/**
 * @class ImageManager
 * @brief Manages cameras, publish NvBufferInfo to ROS2
 */
ImageManager::ImageManager(ROS2Node* ros2_node) : ros2_node_(ros2_node) {
    update_sensor_thread_ = std::thread(&ImageManager::update_sensor_loop, this);
}

ImageManager::~ImageManager() {
    update_sensor_thread_.join();
}

void ImageManager::update_sensor_loop() {
    while (rclcpp::ok())
    {
        auto new_sensor_list = SensorList::instance().get_list();
        if (new_sensor_list != sensor_list_) {  
            /* Sensor list changed */
            // Clear old topics
            for(const auto& sensor: sensor_list_) {
                ros2_node_->remove_topic<perception_interfaces::msg::MonoCameraBuffer>(
                    Utility::get_device_name(sensor.sensor_path)
                );
            }
            image_captures_.clear();

            // Create new topics
            sensor_list_ = new_sensor_list;
            for (const auto& sensor : sensor_list_) {
                if (sensor.type == MONO_CAMERA) {
                    std::string path = sensor.sensor_path;
                    auto capture = std::make_unique<ImageCapture>(path, [this, path](NvBufSurface* surface) {
                        this->on_image(path, surface);
                    });
                    capture->start();
                    image_captures_.push_back(std::move(capture));
                    ros2_node_->create_topic<perception_interfaces::msg::MonoCameraBuffer>(
                        Utility::get_device_name(sensor.sensor_path)
                    );
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

void ImageManager::on_image(const std::string& sensor_path, NvBufSurface* surface) {
    if (!surface || surface->numFilled == 0) return;

    auto msg = std::make_shared<perception_interfaces::msg::MonoCameraBuffer>();
    
    // Identity
    msg->frame_id = sensor_path;
    msg->stamp = ros2_node_->now();
    
    // Geometry
    NvBufSurfaceParams& p = surface->surfaceList[0];
    msg->width = p.width;
    msg->height = p.height;
    msg->stride = p.pitch;
    
    // Format (simplified mapping, adjust if needed)
    msg->pixel_format = perception_interfaces::msg::MonoCameraBuffer::PIXEL_FORMAT_RGB8; // Assuming RGBA from pipeline
    msg->memory_type = perception_interfaces::msg::MonoCameraBuffer::MEMORY_TYPE_NVMM;

    // Buffer handle
    // On Jetson, bufferDesc often holds the dmabuf fd for NVMM memory
    msg->dmabuf_fd = (int32_t)p.bufferDesc; 
    
    ros2_node_->publish<perception_interfaces::msg::MonoCameraBuffer>(sensor_path, *msg);
}
