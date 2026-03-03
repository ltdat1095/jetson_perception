#include "ros2/ROS2Node.hpp"
#include <perception_interfaces/msg/sensor_list.hpp>
#include <perception_interfaces/msg/mono_camera_buffer.hpp>
#include <perception_interfaces/msg/inference_result.hpp>
#include <rclcpp/subscription_traits.hpp>

ROS2Node::ROS2Node(const std::string& node_name) : Node(node_name)
{
}

template<typename T>
void ROS2Node::create_topic(const std::string& topic_name)
{
    if (publishers_.find(topic_name) == publishers_.end()) {
        auto pub = rclcpp::Node::create_publisher<T>(topic_name, 10);
        publishers_[topic_name] = std::dynamic_pointer_cast<rclcpp::PublisherBase>(pub);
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

template<typename T>
void ROS2Node::create_subscription(const std::string& topic_name,
                                   std::function<void(typename T::SharedPtr)> callback)
{
    if (subscriptions_.find(topic_name) == subscriptions_.end()) {
        auto sub = rclcpp::Node::create_subscription<T>(
            topic_name,
            rclcpp::QoS(10),
            [callback](typename T::SharedPtr msg) {
                callback(msg);
            }
        );
        subscriptions_[topic_name] = std::dynamic_pointer_cast<rclcpp::SubscriptionBase>(sub);
    }
}

template<typename T>
void ROS2Node::remove_subscription(const std::string& topic_name)
{
    if (subscriptions_.find(topic_name) != subscriptions_.end()) {
        subscriptions_.erase(topic_name);
    }
}

template<typename T>
std::shared_ptr<rclcpp::Publisher<T>> ROS2Node::create_publisher(const std::string& topic_name, int qos)
{
    if (publishers_.find(topic_name) == publishers_.end()) {
        auto pub = rclcpp::Node::create_publisher<T>(topic_name, qos);
        publishers_[topic_name] = std::dynamic_pointer_cast<rclcpp::PublisherBase>(pub);
        return pub;
    }
    return std::dynamic_pointer_cast<rclcpp::Publisher<T>>(publishers_[topic_name]);
}

// Explicit instantiation for SensorList
template void ROS2Node::create_topic<perception_interfaces::msg::SensorList>(const std::string&);
template void ROS2Node::remove_topic<perception_interfaces::msg::SensorList>(const std::string&);
template void ROS2Node::publish<perception_interfaces::msg::SensorList>(const std::string&, const perception_interfaces::msg::SensorList&);
template void ROS2Node::create_subscription<perception_interfaces::msg::SensorList>(const std::string&, std::function<void(perception_interfaces::msg::SensorList::SharedPtr)>);
template void ROS2Node::remove_subscription<perception_interfaces::msg::SensorList>(const std::string&);

// Explicit instantiation for MonoCameraBuffer
template void ROS2Node::create_topic<perception_interfaces::msg::MonoCameraBuffer>(const std::string&);
template void ROS2Node::remove_topic<perception_interfaces::msg::MonoCameraBuffer>(const std::string&);
template void ROS2Node::publish<perception_interfaces::msg::MonoCameraBuffer>(const std::string&, const perception_interfaces::msg::MonoCameraBuffer&);
template void ROS2Node::create_subscription<perception_interfaces::msg::MonoCameraBuffer>(const std::string&, std::function<void(perception_interfaces::msg::MonoCameraBuffer::SharedPtr)>);
template void ROS2Node::remove_subscription<perception_interfaces::msg::MonoCameraBuffer>(const std::string&);

// Explicit instantiation for InferenceResult
template std::shared_ptr<rclcpp::Publisher<perception_interfaces::msg::InferenceResult>> ROS2Node::create_publisher<perception_interfaces::msg::InferenceResult>(const std::string&, int);
