// Standard lib
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

// ROS lib
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

// App lib
#include "InferenceManager.hpp"

static std::string resolve_config_path()
{
    std::vector<std::string> candidates;

    if (const char* env_path = std::getenv("INFERENCE_CONFIG_PATH"); env_path && *env_path) {
        candidates.emplace_back(env_path);
    }

    try {
        const auto share_dir = ament_index_cpp::get_package_share_directory("inference_node");
        candidates.emplace_back(share_dir + "/config/config.txt");
    } catch (const std::exception&) {
        // Package share might not be available in a non-installed environment.
    }

    candidates.emplace_back("config/config.txt");
    candidates.emplace_back("share/inference_node/config/config.txt");
    candidates.emplace_back("src/inference_node/config/config.txt");

    for (const auto& candidate : candidates) {
        if (std::filesystem::exists(candidate)) {
            return candidate;
        }
    }

    return candidates.front();
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    std::shared_ptr<InferenceManager> inference_manager =
        std::make_shared<InferenceManager>("inference_node");

    const std::string config_path = resolve_config_path();
    inference_manager->set_default_config_path(config_path);
    RCLCPP_INFO(inference_manager->get_node()->get_logger(), "Using config: %s", config_path.c_str());

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(inference_manager->get_node_shared());

    RCLCPP_INFO(inference_manager->get_node()->get_logger(), "Inference node started");

    executor.spin();

    rclcpp::shutdown();
    return 0;
}
