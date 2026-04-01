#include "gateway/GatewayNode.hpp"
#include "MainConfig.hpp"

#include <exception>
#include <iostream>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[])
{
    try {
        rclcpp::init(argc, argv);
        const MainConfig config = MainConfig::load_from_env();
        auto node = std::make_shared<GatewayNode>(config);
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "gateway_node startup failed: " << ex.what() << std::endl;
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        return 1;
    }
}
