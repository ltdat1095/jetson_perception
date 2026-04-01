#ifndef GATEWAY_NODE_MAIN_CONFIG_HPP
#define GATEWAY_NODE_MAIN_CONFIG_HPP

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <stdexcept>

#include <nlohmann/json.hpp>

struct MainConfig {
    std::string stun_server;
    std::string robot_id;
    std::string signaling_server;

    static MainConfig load_from_env()
    {
        const char* path = std::getenv("GATEWAY_CONFIG_PATH");
        if (path == nullptr || path[0] == '\0') {
            throw std::runtime_error("GATEWAY_CONFIG_PATH is not set");
        }

        std::ifstream stream(path);
        if (!stream.is_open()) {
            throw std::runtime_error(std::string("Failed to open gateway config file: ") + path);
        }

        std::stringstream buffer;
        buffer << stream.rdbuf();

        nlohmann::json json;
        try {
            json = nlohmann::json::parse(buffer.str());
        } catch (const std::exception& ex) {
            throw std::runtime_error(std::string("Failed to parse gateway config file: ") + ex.what());
        }

        MainConfig config;
        config.stun_server = require_string(json, "stun_server");
        config.robot_id = require_string(json, "robot_id");
        config.signaling_server = require_string(json, "signaling_server");
        return config;
    }

private:
    static std::string require_string(const nlohmann::json& json, const char* key)
    {
        if (!json.contains(key) || !json.at(key).is_string()) {
            throw std::runtime_error(std::string("Missing or invalid gateway config field: ") + key);
        }
        const std::string value = json.at(key).get<std::string>();
        if (value.empty()) {
            throw std::runtime_error(std::string("Gateway config field must not be empty: ") + key);
        }
        return value;
    }
};

#endif
