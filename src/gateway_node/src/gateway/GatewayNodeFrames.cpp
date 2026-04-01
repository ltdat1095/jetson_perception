#include "gateway/GatewayNode.hpp"

#include <algorithm>

#include "utility/DmabufFrameUtils.hpp"
#include "utility/FrameOverlay.hpp"

void GatewayNode::on_socket_frame(const std::string& camera_topic, const ipc::FdFramePacket& packet, int dmabuf_fd)
{
    auto imported_frame = utility::import_dmabuf_to_rgb(packet, dmabuf_fd);
    if (!imported_frame.has_value()) {
        return;
    }

    std::vector<std::shared_ptr<WebRtcSession>> sessions;
    perception_interfaces::msg::InferenceResult::SharedPtr latest_inference;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = topic_states_.find(camera_topic);
        if (it == topic_states_.end()) {
            return;
        }
        it->second.width = imported_frame->width;
        it->second.height = imported_frame->height;
        it->second.latest_sequence = packet.sequence;
        it->second.latest_stamp_nsec = packet.stamp_nsec;
        latest_inference = it->second.latest_inference;
        auto& active_sessions = it->second.sessions;
        active_sessions.erase(
            std::remove_if(
                active_sessions.begin(),
                active_sessions.end(),
                [&sessions](const std::shared_ptr<WebRtcSession>& session) {
                    if (!session) {
                        return true;
                    }
                    sessions.push_back(session);
                    return false;
                }),
            active_sessions.end());
    }

    if (latest_inference && !latest_inference->objects.empty()) {
        utility::overlay_inference(
            imported_frame->rgb,
            imported_frame->width,
            imported_frame->height,
            *latest_inference);
    }

    for (const auto& session : sessions) {
        session->push_frame(imported_frame->rgb, packet.sequence, packet.stamp_nsec);
    }
}
