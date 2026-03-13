#include "ros2/ROS2Node.hpp"
#include <perception_interfaces/msg/sensor_list.hpp>
#include <sensor_msgs/msg/image.hpp>

ROS2Node::ROS2Node(const std::string& node_name) : Node(node_name)
{
}

template<typename T>
void ROS2Node::create_topic(const std::string& topic_name)
{
    if (publishers_.find(topic_name) == publishers_.end()) {
        publishers_[topic_name] = this->create_publisher<T>(topic_name, 10);
    }
}

template<typename T>
void ROS2Node::remove_topic(const std::string& topic_name)
{
    if (publishers_.find(topic_name) != publishers_.end()) {
        publishers_.erase(topic_name);
    }
}

template<typename T>
void ROS2Node::publish(const std::string& topic_name, const T& msg)
{
    if (publishers_.find(topic_name) == publishers_.end()) {
        this->create_topic<T>(topic_name);
    }

    auto pub = std::dynamic_pointer_cast<rclcpp::Publisher<T>>(publishers_[topic_name]);
    if (pub) {
        pub->publish(msg);
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to cast publisher for topic: %s", topic_name.c_str());
    }
}

// Explicit instantiation
template void ROS2Node::create_topic<perception_interfaces::msg::SensorList>(const std::string&);
template void ROS2Node::remove_topic<perception_interfaces::msg::SensorList>(const std::string&);
template void ROS2Node::publish<perception_interfaces::msg::SensorList>(const std::string&, const perception_interfaces::msg::SensorList&);

template void ROS2Node::create_topic<sensor_msgs::msg::Image>(const std::string&);
template void ROS2Node::remove_topic<sensor_msgs::msg::Image>(const std::string&);
template void ROS2Node::publish<sensor_msgs::msg::Image>(const std::string&, const sensor_msgs::msg::Image&);
