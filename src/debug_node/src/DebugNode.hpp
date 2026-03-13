#ifndef DEBUG_NODE_HPP
#define DEBUG_NODE_HPP

#include <map>
#include <memory>
#include <mutex>
#include <string>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <perception_interfaces/msg/inference_result.hpp>
#include <perception_interfaces/msg/sensor_list.hpp>

#include "ipc/FdReceiver.hpp"

class DebugNode : public rclcpp::Node
{
public:
    DebugNode();
    ~DebugNode() override;

private:
    struct TopicState {
        std::unique_ptr<ipc::FdReceiver> fd_receiver;
        rclcpp::Subscription<perception_interfaces::msg::InferenceResult>::SharedPtr inference_sub;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr raw_image_pub;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_pub;
        std::map<uint64_t, sensor_msgs::msg::Image> pending_images;
        std::map<uint64_t, perception_interfaces::msg::InferenceResult::SharedPtr> pending_inference;
    };

    static constexpr size_t kMaxPendingFrames = 12;

    std::mutex mutex_;
    std::map<std::string, TopicState> topic_states_;
    rclcpp::Subscription<perception_interfaces::msg::SensorList>::SharedPtr sensor_list_sub_;

    void on_sensor_list(const perception_interfaces::msg::SensorList::SharedPtr msg);
    void ensure_topic_state(const std::string& camera_topic);
    void on_inference(
        const std::string& camera_topic,
        const perception_interfaces::msg::InferenceResult::SharedPtr msg);
    void on_socket_frame(
        const std::string& camera_topic,
        const ipc::FdFramePacket& packet,
        int dmabuf_fd);
    void trim_pending_locked(TopicState& state);
    void try_publish_matched_locked(const std::string& camera_topic, TopicState& state, uint64_t sequence);

    static std::string normalize_topic(const std::string& topic_name);
    static std::string annotated_topic_name(const std::string& camera_topic);
    static void draw_overlays(
        cv::Mat& frame,
        const perception_interfaces::msg::InferenceResult::SharedPtr& inference);
};

#endif
