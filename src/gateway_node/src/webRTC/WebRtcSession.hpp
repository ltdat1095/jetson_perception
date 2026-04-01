#ifndef GATEWAY_WEBRTC_SESSION_HPP
#define GATEWAY_WEBRTC_SESSION_HPP

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/webrtc/webrtc.h>
#include <rclcpp/logger.hpp>

#include <perception_interfaces/msg/inference_result.hpp>

class WebRtcSession : public std::enable_shared_from_this<WebRtcSession>
{
public:
    using ClosedCallback = std::function<void(const std::shared_ptr<WebRtcSession>&)>;
    using SignalSender = std::function<void(const std::string& signal_type, const std::string& payload)>;

    WebRtcSession(
        rclcpp::Logger logger,
        std::string session_id,
        std::string camera_topic,
        std::string stream_id,
        uint32_t width,
        uint32_t height,
        std::string stun_server,
        SignalSender signal_sender,
        ClosedCallback closed_callback);
    ~WebRtcSession();

    const std::string& session_id() const { return session_id_; }
    const std::string& camera_topic() const { return camera_topic_; }
    const std::string& stream_id() const { return stream_id_; }

    void push_frame(const std::vector<uint8_t>& rgb, uint64_t sequence, int64_t stamp_nsec);
    void send_metadata(const perception_interfaces::msg::InferenceResult::SharedPtr& msg);
    void handle_offer(const std::string& sdp_text);
    void handle_remote_ice(const std::string& candidate, guint mline_index);
    void shutdown();

private:
    rclcpp::Logger logger_;
    std::string session_id_;
    std::string camera_topic_;
    std::string stream_id_;
    GstElement* pipeline_ = nullptr;
    GstElement* appsrc_ = nullptr;
    GstElement* payloader_ = nullptr;
    GstElement* rtp_capsfilter_ = nullptr;
    GstElement* webrtcbin_ = nullptr;
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    std::string stun_server_;
    SignalSender signal_sender_;
    ClosedCallback closed_callback_;
    uint64_t pushed_frame_count_ = 0;

    static void on_ice_candidate_static(
        GstElement*,
        guint mlineindex,
        gchar* candidate,
        gpointer user_data);
    static void on_answer_created_static(GstPromise* promise, gpointer user_data);

    void build_pipeline();
    void configure_negotiated_video_payload_type(const GstSDPMessage* sdp);
    void on_answer_created(GstPromise* promise);
    void send_ice_candidate(guint mline_index, const std::string& candidate);
};

#endif
