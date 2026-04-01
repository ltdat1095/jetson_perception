#include "webRTC/WebRtcSession.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <vector>

#include <gst/sdp/sdp.h>
#include <rclcpp/rclcpp.hpp>

#include "utility/Utils.hpp"

namespace {
constexpr GstClockTime kFrameDuration = GST_SECOND / 30;

std::optional<guint> extract_vp8_payload_type(const GstSDPMessage* sdp)
{
    if (!sdp) {
        return std::nullopt;
    }

    const guint media_count = gst_sdp_message_medias_len(sdp);
    for (guint media_index = 0; media_index < media_count; ++media_index) {
        const GstSDPMedia* media = gst_sdp_message_get_media(sdp, media_index);
        if (!media) {
            continue;
        }
        if (std::strcmp(gst_sdp_media_get_media(media), "video") != 0) {
            continue;
        }

        const guint attribute_count = gst_sdp_media_attributes_len(media);
        for (guint attr_index = 0; attr_index < attribute_count; ++attr_index) {
            const GstSDPAttribute* attribute = gst_sdp_media_get_attribute(media, attr_index);
            if (!attribute || !attribute->key || !attribute->value) {
                continue;
            }
            if (std::strcmp(attribute->key, "rtpmap") != 0) {
                continue;
            }

            unsigned int payload_type = 0;
            char encoding[32] = {};
            if (std::sscanf(attribute->value, "%u %31[^/]/", &payload_type, encoding) == 2 &&
                std::strcmp(encoding, "VP8") == 0) {
                return static_cast<guint>(payload_type);
            }
        }
    }

    return std::nullopt;
}

std::string summarize_sdp(const std::string& sdp)
{
    std::stringstream input(sdp);
    std::string line;
    std::vector<std::string> interesting;

    while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }

        if (line.rfind("m=", 0) == 0 ||
            line.rfind("a=mid:", 0) == 0 ||
            line.rfind("a=fingerprint:", 0) == 0 ||
            line.rfind("a=setup:", 0) == 0 ||
            line.rfind("a=ice-ufrag:", 0) == 0 ||
            line.rfind("a=ice-pwd:", 0) == 0) {
            interesting.push_back(line);
        }
    }

    std::string summary;
    for (size_t i = 0; i < interesting.size(); ++i) {
        if (i > 0) {
            summary += " | ";
        }
        summary += interesting[i];
    }
    return summary;
}
}

WebRtcSession::WebRtcSession(
    rclcpp::Logger logger,
    std::string session_id,
    std::string camera_topic,
    std::string stream_id,
    uint32_t width,
    uint32_t height,
    std::string stun_server,
    SignalSender signal_sender,
    ClosedCallback closed_callback)
    : logger_(std::move(logger)),
      session_id_(std::move(session_id)),
      camera_topic_(std::move(camera_topic)),
      stream_id_(std::move(stream_id)),
      width_(width),
      height_(height),
      stun_server_(std::move(stun_server)),
      signal_sender_(std::move(signal_sender)),
      closed_callback_(std::move(closed_callback))
{
    build_pipeline();
}

WebRtcSession::~WebRtcSession()
{
    shutdown();
}

void WebRtcSession::push_frame(const std::vector<uint8_t>& rgb, uint64_t sequence, int64_t stamp_nsec)
{
    if (!pipeline_ || !appsrc_ || rgb.empty()) {
        return;
    }

    GstBuffer* buffer = gst_buffer_new_allocate(nullptr, rgb.size(), nullptr);
    if (!buffer) {
        return;
    }

    gst_buffer_fill(buffer, 0, rgb.data(), rgb.size());
    const GstClockTime pts = static_cast<GstClockTime>(pushed_frame_count_) * kFrameDuration;
    GST_BUFFER_PTS(buffer) = pts;
    GST_BUFFER_DTS(buffer) = GST_CLOCK_TIME_NONE;
    GST_BUFFER_DURATION(buffer) = kFrameDuration;
    GST_BUFFER_OFFSET(buffer) = sequence;

    const GstFlowReturn flow_result = gst_app_src_push_buffer(GST_APP_SRC(appsrc_), buffer);
    if (flow_result != GST_FLOW_OK) {
        RCLCPP_WARN(logger_, "Failed to push frame for %s: %d", camera_topic_.c_str(), static_cast<int>(flow_result));
        return;
    }

    ++pushed_frame_count_;
    if (pushed_frame_count_ == 1 || (pushed_frame_count_ % 60) == 0) {
        RCLCPP_INFO(
            logger_,
            "Pushed frame %" PRIu64 " for %s",
            static_cast<uint64_t>(pushed_frame_count_),
            camera_topic_.c_str());
    }
}

void WebRtcSession::send_metadata(const perception_interfaces::msg::InferenceResult::SharedPtr& msg)
{
    (void)msg;
}

void WebRtcSession::shutdown()
{
    if (pipeline_) {
        gst_element_set_state(pipeline_, GST_STATE_NULL);
        if (appsrc_) {
            gst_object_unref(appsrc_);
            appsrc_ = nullptr;
        }
        if (webrtcbin_) {
            gst_object_unref(webrtcbin_);
            webrtcbin_ = nullptr;
        }
        gst_object_unref(pipeline_);
        pipeline_ = nullptr;
    }
}

void WebRtcSession::on_ice_candidate_static(
    GstElement*,
    guint mlineindex,
    gchar* candidate,
    gpointer user_data)
{
    static_cast<WebRtcSession*>(user_data)->send_ice_candidate(mlineindex, candidate ? candidate : "");
}

void WebRtcSession::on_answer_created_static(GstPromise* promise, gpointer user_data)
{
    static_cast<WebRtcSession*>(user_data)->on_answer_created(promise);
}

void WebRtcSession::build_pipeline()
{
    const std::string pipeline_description =
        "appsrc name=src is-live=true format=time do-timestamp=false block=false "
        "caps=video/x-raw,format=RGB,width=" + std::to_string(width_) +
        ",height=" + std::to_string(height_) +
        ",framerate=30/1 ! queue max-size-buffers=1 leaky=downstream ! "
        "videoconvert ! video/x-raw,format=I420 ! "
        "queue max-size-buffers=1 leaky=downstream ! "
        "vp8enc deadline=1 keyframe-max-dist=30 threads=4 cpu-used=12 error-resilient=partitions lag-in-frames=0 ! "
        "rtpvp8pay name=pay picture-id-mode=15-bit pt=96 ! "
        "capsfilter name=rtp_caps caps=application/x-rtp,media=video,encoding-name=VP8,clock-rate=90000,payload=96 ! "
        "webrtcbin name=webrtc bundle-policy=max-bundle";

    GError* error = nullptr;
    pipeline_ = gst_parse_launch(pipeline_description.c_str(), &error);
    if (!pipeline_) {
        const char* message = error ? error->message : "unknown error";
        RCLCPP_ERROR(logger_, "Failed to create pipeline for %s: %s", camera_topic_.c_str(), message);
        if (error) {
            g_error_free(error);
        }
        return;
    }
    if (error) {
        g_error_free(error);
    }

    appsrc_ = gst_bin_get_by_name(GST_BIN(pipeline_), "src");
    payloader_ = gst_bin_get_by_name(GST_BIN(pipeline_), "pay");
    rtp_capsfilter_ = gst_bin_get_by_name(GST_BIN(pipeline_), "rtp_caps");
    webrtcbin_ = gst_bin_get_by_name(GST_BIN(pipeline_), "webrtc");
    if (!appsrc_ || !payloader_ || !rtp_capsfilter_ || !webrtcbin_) {
        RCLCPP_ERROR(logger_, "Pipeline missing required elements for %s", camera_topic_.c_str());
        shutdown();
        return;
    }

    g_object_set(
        G_OBJECT(appsrc_),
        "stream-type",
        0,
        "is-live",
        TRUE,
        "format",
        GST_FORMAT_TIME,
        "block",
        FALSE,
        nullptr);

    if (!stun_server_.empty()) {
        g_object_set(G_OBJECT(webrtcbin_), "stun-server", stun_server_.c_str(), nullptr);
    }

    GstCaps* video_caps =
        gst_caps_from_string("application/x-rtp,media=video,encoding-name=VP8,clock-rate=90000");
    if (video_caps) {
        GstWebRTCRTPTransceiver* transceiver = nullptr;
        g_signal_emit_by_name(
            webrtcbin_,
            "add-transceiver",
            GST_WEBRTC_RTP_TRANSCEIVER_DIRECTION_SENDONLY,
            video_caps,
            &transceiver);
        if (transceiver) {
            gst_object_unref(transceiver);
        }
        gst_caps_unref(video_caps);
    }

    g_signal_connect(webrtcbin_, "on-ice-candidate", G_CALLBACK(&WebRtcSession::on_ice_candidate_static), this);

    gst_element_set_state(pipeline_, GST_STATE_PLAYING);
}

void WebRtcSession::handle_offer(const std::string& sdp_text)
{
    if (sdp_text.empty()) {
        return;
    }

    GstSDPMessage* sdp = nullptr;
    if (gst_sdp_message_new(&sdp) != GST_SDP_OK) {
        return;
    }
    if (gst_sdp_message_parse_buffer(
            reinterpret_cast<const guint8*>(sdp_text.data()),
            sdp_text.size(),
            sdp) != GST_SDP_OK) {
        gst_sdp_message_free(sdp);
        return;
    }

    configure_negotiated_video_payload_type(sdp);

    GstWebRTCSessionDescription* offer =
        gst_webrtc_session_description_new(GST_WEBRTC_SDP_TYPE_OFFER, sdp);
    GstPromise* remote_promise = gst_promise_new();
    g_signal_emit_by_name(webrtcbin_, "set-remote-description", offer, remote_promise);
    gst_promise_interrupt(remote_promise);
    gst_promise_unref(remote_promise);
    gst_webrtc_session_description_free(offer);

    GstPromise* answer_promise =
        gst_promise_new_with_change_func(&WebRtcSession::on_answer_created_static, this, nullptr);
    g_signal_emit_by_name(webrtcbin_, "create-answer", nullptr, answer_promise);
}

void WebRtcSession::configure_negotiated_video_payload_type(const GstSDPMessage* sdp)
{
    const auto payload_type = extract_vp8_payload_type(sdp);
    if (!payload_type.has_value()) {
        RCLCPP_WARN(logger_, "Could not determine negotiated VP8 payload type for %s", camera_topic_.c_str());
        return;
    }

    if (payloader_) {
        g_object_set(G_OBJECT(payloader_), "pt", payload_type.value(), nullptr);
    }
    if (rtp_capsfilter_) {
        GstCaps* caps = gst_caps_new_simple(
            "application/x-rtp",
            "media",
            G_TYPE_STRING,
            "video",
            "encoding-name",
            G_TYPE_STRING,
            "VP8",
            "clock-rate",
            G_TYPE_INT,
            90000,
            "payload",
            G_TYPE_INT,
            static_cast<int>(payload_type.value()),
            nullptr);
        if (caps) {
            g_object_set(G_OBJECT(rtp_capsfilter_), "caps", caps, nullptr);
            gst_caps_unref(caps);
        }
    }

    RCLCPP_INFO(
        logger_,
        "Configured negotiated VP8 payload type for %s: %u",
        camera_topic_.c_str(),
        payload_type.value());
}

void WebRtcSession::on_answer_created(GstPromise* promise)
{
    const GstStructure* reply = gst_promise_get_reply(promise);
    GstWebRTCSessionDescription* answer = nullptr;
    gst_structure_get(reply, "answer", GST_TYPE_WEBRTC_SESSION_DESCRIPTION, &answer, nullptr);
    gst_promise_unref(promise);
    if (!answer) {
        return;
    }

    GstPromise* local_promise = gst_promise_new();
    g_signal_emit_by_name(webrtcbin_, "set-local-description", answer, local_promise);
    gst_promise_interrupt(local_promise);
    gst_promise_unref(local_promise);

    gchar* sdp_text = gst_sdp_message_as_text(answer->sdp);
    const std::string payload = utility::build_answer_payload_json(sdp_text ? sdp_text : "");
    RCLCPP_INFO(
        logger_,
        "Sending answer for %s: %s",
        camera_topic_.c_str(),
        summarize_sdp(sdp_text ? sdp_text : "").c_str());
    if (sdp_text) {
        g_free(sdp_text);
    }

    if (signal_sender_) {
        signal_sender_("answer", payload);
    }
    gst_webrtc_session_description_free(answer);
}

void WebRtcSession::handle_remote_ice(const std::string& candidate, guint mline_index)
{
    if (candidate.empty()) {
        return;
    }

    g_signal_emit_by_name(webrtcbin_, "add-ice-candidate", mline_index, candidate.c_str());
}

void WebRtcSession::send_ice_candidate(guint mline_index, const std::string& candidate)
{
    if (!signal_sender_) {
        return;
    }

    const std::string payload = utility::build_ice_payload_json(candidate, mline_index);
    RCLCPP_INFO(
        logger_,
        "Sending ICE for %s: mline=%u candidate=%s",
        camera_topic_.c_str(),
        mline_index,
        candidate.c_str());
    signal_sender_("ice_candidate", payload);
}
