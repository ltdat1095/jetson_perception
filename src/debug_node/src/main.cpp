#include "DebugNode.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DebugNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
