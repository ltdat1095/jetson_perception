#ifndef INFERENCE_MANAGER_HPP
#define INFERENCE_MANAGER_HPP

#include <string>
#include <memory>
#include <vector>
#include <map>
#include <mutex>
#include <condition_variable>
#include <fstream>
#include <sstream>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/rtsp-server/rtsp-server.h>

#include <perception_interfaces/msg/mono_camera_buffer.hpp>
#include <perception_interfaces/msg/sensor_list.hpp>
#include <perception_interfaces/msg/inference_result.hpp>
#include <perception_interfaces/msg/detected_object.hpp>

#include "gstnvdsmeta.h"
#include "nvdsmeta_schema.h"
#include "ros2/ROS2Node.hpp"

/**
 * @struct InferenceConfig
 * @brief Configuration for inference pipeline
 */
struct InferenceConfig {
    // Model config (from [property] section)
    std::string model_engine_file;
    std::string custom_network_config;
    std::string labelfile_path;
    std::string parse_bbox_func_name;
    std::string custom_lib_path;
    int batch_size = 1;
    int num_detected_classes = 80;
    int network_mode = 2;
    int gpu_id = 0;

    // Pipeline config (from [pipeline] section)
    int width = 1920;
    int height = 1080;
    int framerate = 30;
    std::string format = "RGBA";
    std::string output_format = "I420";

    // Detection threshold
    float pre_cluster_threshold = 0.25;
};

/**
 * @class InferenceManager
 * @brief Manages DeepStream pipeline for inference
 */
class InferenceManager {
public:
    /**
     * @brief Constructor
     * @param node_name Name for this node (used for ROS2)
     */
    InferenceManager(const std::string& node_name);

    /**
     * @brief Destructor
     */
    ~InferenceManager();

    /**
     * @brief Start inference on a camera topic
     * @param topic_name ROS2 topic to subscribe to
     * @param config_path Path to DeepStream config file
     */
    void start_inference(const std::string& topic_name, const std::string& config_path);

    /**
     * @brief Stop inference on a camera topic
     * @param topic_name ROS2 topic to unsubscribe from
     */
    void stop_inference(const std::string& topic_name);

    /**
     * @brief Process incoming camera frame
     * @param topic_name Source topic
     * @param msg Camera buffer message
     */
    void on_camera_frame(const std::string& topic_name,
                         const perception_interfaces::msg::MonoCameraBuffer::SharedPtr msg);

    /**
     * @brief Get the ROS2 node pointer
     */
    rclcpp::Node* get_node() { return ros2_node_.get(); }

    /**
     * @brief Get the ROS2 node shared pointer (safe ownership for executors)
     */
    rclcpp::Node::SharedPtr get_node_shared() {
        return std::static_pointer_cast<rclcpp::Node>(ros2_node_);
    }

    /**
     * @brief Set the default config path
     * @param config_path Path to DeepStream config file
     */
    void set_default_config_path(const std::string& config_path);

    /**
     * @brief Parse config file
     * @param config_path Path to config file
     * @return InferenceConfig parsed configuration
     */
    static InferenceConfig parse_config(const std::string& config_path);

private:
    // Callback data structure to pass topic name to GstAppSink callback
    struct CallbackData {
        InferenceManager* manager;
        std::string topic_name;
    };

    struct InferencePipeline {
        std::string topic_name;
        std::string config_path;
        std::string inference_topic;
        GstElement* pipeline = nullptr;
        GstElement* appsink = nullptr;
        GMainLoop* loop = nullptr;
        std::thread gst_thread;
        bool running = false;
        rclcpp::Publisher<perception_interfaces::msg::InferenceResult>::SharedPtr publisher = nullptr;
        CallbackData* callback_data = nullptr;
    };

    std::string node_name_;
    std::shared_ptr<ROS2Node> ros2_node_;
    std::map<std::string, std::shared_ptr<InferencePipeline>> pipelines_;
    std::mutex mutex_;

    // For frame injection
    GstElement* create_pipeline(const InferenceConfig& config);
    static GstFlowReturn new_sample_callback(GstAppSink* sink, gpointer user_data);
    static gboolean bus_callback(GstBus* bus, GstMessage* msg, gpointer data);

    void setup_ros_subscriptions();

    // Parsed config (cached)
    InferenceConfig current_config_;
};

#endif // INFERENCE_MANAGER_HPP
