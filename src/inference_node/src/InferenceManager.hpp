#ifndef INFERENCE_MANAGER_HPP
#define INFERENCE_MANAGER_HPP

#include <atomic>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <gst/allocators/gstdmabuf.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <gst/video/gstvideometa.h>

#include <perception_interfaces/msg/detected_object.hpp>
#include <perception_interfaces/msg/inference_result.hpp>
#include <perception_interfaces/msg/sensor_list.hpp>

#include "gstnvdsmeta.h"
#include "ipc/FdReceiver.hpp"
#include "nvdsmeta_schema.h"
#include "ros2/ROS2Node.hpp"

struct InferenceConfig {
    std::string model_engine_file;
    std::string custom_network_config;
    std::string labelfile_path;
    std::string parse_bbox_func_name;
    std::string custom_lib_path;
    int batch_size = 1;
    int num_detected_classes = 80;
    int network_mode = 2;
    int gpu_id = 0;

    int width = 1920;
    int height = 1080;
    int framerate = 30;
    std::string format = "RGBA";
    std::string output_format = "I420";
    bool debug_pipeline = false;

    float pre_cluster_threshold = 0.25;
};

class InferenceManager {
public:
    InferenceManager(const std::string& node_name);
    ~InferenceManager();

    void start_inference(const std::string& topic_name, const std::string& config_path);
    void stop_inference(const std::string& topic_name);

    rclcpp::Node* get_node() { return ros2_node_.get(); }
    rclcpp::Node::SharedPtr get_node_shared() {
        return std::static_pointer_cast<rclcpp::Node>(ros2_node_);
    }

    void set_default_config_path(const std::string& config_path);
    static InferenceConfig parse_config(const std::string& config_path);

private:
    struct CallbackData {
        InferenceManager* manager;
        std::string topic_name;
    };

    struct FrameIdentity {
        uint64_t sequence = 0;
        int64_t stamp_nsec = 0;
    };

    struct InferencePipeline {
        std::string topic_name;
        std::string config_path;
        std::string inference_topic;
        GstElement* pipeline = nullptr;
        GstElement* appsink = nullptr;
        GMainLoop* loop = nullptr;
        std::thread gst_thread;
        std::unique_ptr<ipc::FdReceiver> fd_receiver;
        std::atomic<bool> running{false};
        rclcpp::Publisher<perception_interfaces::msg::InferenceResult>::SharedPtr publisher = nullptr;
        CallbackData* callback_data = nullptr;
        std::unordered_map<uint64_t, FrameIdentity> pending_frames;
    };

    void setup_ros_subscriptions();
    void on_camera_frame(const std::shared_ptr<InferencePipeline>& pipeline,
                         const ipc::FdFramePacket& packet,
                         int dmabuf_fd);

    GstElement* create_pipeline(const InferenceConfig& config, const std::string& config_path);
    static GstFlowReturn new_sample_callback(GstAppSink* sink, gpointer user_data);
    static gboolean bus_callback(GstBus* bus, GstMessage* msg, gpointer data);

    std::string node_name_;
    std::shared_ptr<ROS2Node> ros2_node_;
    std::map<std::string, std::shared_ptr<InferencePipeline>> pipelines_;
    std::mutex mutex_;
    GstAllocator* dmabuf_allocator_ = nullptr;
    InferenceConfig current_config_;
};

#endif // INFERENCE_MANAGER_HPP
