#ifndef ROS2_NODE_HPP
#define ROS2_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <map>
#include <memory>
#include <functional>

class ROS2Node : public rclcpp::Node
{
public:
    ROS2Node(const std::string& node_name);

    template<typename T>
    void create_topic(const std::string& topic_name);

    template<typename T>
    void remove_topic(const std::string& topic_name);

    template<typename T>
    void publish(const std::string& topic_name, const T& msg);

    template<typename T>
    void create_subscription(const std::string& topic_name,
                           std::function<void(typename T::SharedPtr)> callback);

    template<typename T>
    void remove_subscription(const std::string& topic_name);

    template<typename T>
    std::shared_ptr<rclcpp::Publisher<T>> create_publisher(const std::string& topic_name, int qos = 10);

private:
    std::map<std::string, rclcpp::PublisherBase::SharedPtr> publishers_;
    std::map<std::string, rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};

#endif // ROS2_NODE_HPP
