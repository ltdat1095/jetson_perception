#ifndef GATEWAY_NODE_HPP
#define GATEWAY_NODE_HPP

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <libsoup/soup.h>
#include <rclcpp/rclcpp.hpp>

#include <perception_interfaces/msg/inference_result.hpp>
#include <perception_interfaces/msg/sensor_list.hpp>

#include "MainConfig.hpp"
#include "webRTC/WebRtcSession.hpp"
#include "ipc/FdReceiver.hpp"
#include "signaling/RobotSignalingClient.hpp"

class GatewayNode : public rclcpp::Node
{
public:
    explicit GatewayNode(const MainConfig& config);
    ~GatewayNode() override;

private:
    struct StreamInfo {
        std::string id;
        std::string topic;
    };

    struct TopicState {
        StreamInfo stream;
        std::unique_ptr<ipc::FdReceiver> fd_receiver;
        rclcpp::Subscription<perception_interfaces::msg::InferenceResult>::SharedPtr inference_sub;
        uint32_t width = 0;
        uint32_t height = 0;
        uint64_t latest_sequence = 0;
        int64_t latest_stamp_nsec = 0;
        perception_interfaces::msg::InferenceResult::SharedPtr latest_inference;
        std::vector<std::shared_ptr<WebRtcSession>> sessions;
    };

    std::mutex mutex_;
    std::map<std::string, TopicState> topic_states_;
    std::map<std::string, std::string> stream_topics_by_id_;
    rclcpp::Subscription<perception_interfaces::msg::SensorList>::SharedPtr sensor_list_sub_;

    std::string stun_server_;
    std::string robot_id_;
    std::string signaling_server_;
    std::unique_ptr<signaling::RobotSignalingClient> signaling_client_;

    GMainContext* glib_context_ = nullptr;
    GMainLoop* glib_loop_ = nullptr;
    SoupServer* soup_server_ = nullptr;
    std::thread glib_thread_;
    std::atomic<bool> gst_initialized_{false};

    void on_sensor_list(const perception_interfaces::msg::SensorList::SharedPtr msg);
    void ensure_topic_state(const std::string& camera_topic);
    std::optional<std::string> select_camera_topic_locked() const;
    void on_socket_frame(const std::string& camera_topic, const ipc::FdFramePacket& packet, int dmabuf_fd);
    void on_inference(
        const std::string& camera_topic,
        const perception_interfaces::msg::InferenceResult::SharedPtr msg);
    void on_signaling_message(const signaling::SignalEnvelope& envelope);

    void start_gateway();
    void stop_gateway();
    void register_http_handlers();
    void handle_root_request(SoupServerMessage* msg);
    void handle_streams_request(SoupServerMessage* msg);
    void handle_health_request(SoupServerMessage* msg);
    void handle_websocket(SoupServerMessage* msg, SoupWebsocketConnection* connection);

    std::vector<StreamInfo> current_streams_locked() const;
    std::shared_ptr<WebRtcSession> create_session(
        const std::string& camera_topic,
        const std::string& session_id);
    std::shared_ptr<WebRtcSession> find_session_locked(const std::string& session_id) const;
    void remove_session(const std::string& camera_topic, const std::shared_ptr<WebRtcSession>& session);

    static const char* const kBindAddress;
    static constexpr int kHttpPort = 8080;
};

#endif
