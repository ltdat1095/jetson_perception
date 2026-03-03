// Standard lib
#include <iostream>
#include <string>
#include <filesystem>
#include <vector>

// ROS lib
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <perception_interfaces/msg/sensor_list.hpp>

// App lib
// #include <Const.hpp>
#include "image/ImageManager.hpp"
#include "sensor_list/SensorList.hpp"
#include "ros2/ROS2Node.hpp"


int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);

	SensorList::instance().start_scan();

    // Create executor to handle callbacks (if any) while we loop
	std::shared_ptr<ROS2Node> ros2_node = std::make_shared<ROS2Node>("live_sensors_node");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(ros2_node);

    std::unique_ptr<ImageManager> image_manager = std::make_unique<ImageManager>(ros2_node.get());

    while (rclcpp::ok())
    {
        auto sensor_list = SensorList::instance().get_list();
        
        perception_interfaces::msg::SensorList msg;
        for (const auto& s : sensor_list) {
            perception_interfaces::msg::SensorInfo info_msg;
            info_msg.sensor_path = s.sensor_path;
            info_msg.type = static_cast<uint8_t>(s.type);
            msg.sensors.push_back(info_msg);
        }

        ros2_node->create_topic<perception_interfaces::msg::SensorList>("/sensor_list");
        ros2_node->publish<perception_interfaces::msg::SensorList>("/sensor_list", msg);
        // for (const auto& sensor : sensor_list)
        // {
        //     // Get format
        //     struct v4l2_format fmt = Utility::get_image_format(sensor.sensor_path);
        //     sensor.image_width = fmt.fmt.pix.width;
        //     sensor.image_height = fmt.fmt.pix.height;
                
        //     // Convert pixel format to string (4 chars)
        //     char pixel_format_str[5] = {0};
        //     uint32_t pf = fmt.fmt.pix.pixelformat;
        //     pixel_format_str[0] = (char)(pf & 0xFF);
        //     pixel_format_str[1] = (char)((pf >> 8) & 0xFF);
        //     pixel_format_str[2] = (char)((pf >> 16) & 0xFF);
        //     pixel_format_str[3] = (char)((pf >> 24) & 0xFF);
        //     sensor.pixel_format = std::string(pixel_format_str);
        // }
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

	rclcpp::shutdown();

	return 0;
}
