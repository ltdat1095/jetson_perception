#ifndef ROS2_NODE_HPP
#define ROS2_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <map>
#include <memory>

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

private:
    std::map<std::string, rclcpp::PublisherBase::SharedPtr> publishers_;
};

#endif // ROS2_NODE_HPP
