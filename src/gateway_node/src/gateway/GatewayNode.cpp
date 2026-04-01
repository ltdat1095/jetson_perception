#include "gateway/GatewayNode.hpp"

#include <algorithm>

#include <rclcpp/rclcpp.hpp>

#include "utility/Utils.hpp"

const char* const GatewayNode::kBindAddress = "0.0.0.0";

GatewayNode::GatewayNode(const MainConfig& config)
    : Node("gateway_node")
{
    stun_server_ = config.stun_server;
    robot_id_ = config.robot_id;
    signaling_server_ = config.signaling_server;

    sensor_list_sub_ = create_subscription<perception_interfaces::msg::SensorList>(
        "/sensor_list",
        rclcpp::QoS(10),
        [this](const perception_interfaces::msg::SensorList::SharedPtr msg) {
            on_sensor_list(msg);
        });

    signaling_client_ = std::make_unique<signaling::RobotSignalingClient>(
        get_logger(),
        signaling_server_,
        robot_id_,
        [this](const signaling::SignalEnvelope& envelope) {
            on_signaling_message(envelope);
        });
    signaling_client_->start();

    start_gateway();
    RCLCPP_INFO(
        get_logger(),
        "gateway_node started on %s:%d and signaling to %s as %s",
        kBindAddress,
        kHttpPort,
        signaling_server_.c_str(),
        robot_id_.c_str());
}

GatewayNode::~GatewayNode()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& [_, state] : topic_states_) {
            if (state.fd_receiver) {
                state.fd_receiver->stop();
            }
            for (auto& session : state.sessions) {
                if (session) {
                    session->shutdown();
                }
            }
        }
    }
    if (signaling_client_) {
        signaling_client_->stop();
    }
    stop_gateway();
}

void GatewayNode::on_sensor_list(const perception_interfaces::msg::SensorList::SharedPtr msg)
{
    for (const auto& sensor : msg->sensors) {
        if (!sensor.sensor_path.empty()) {
            ensure_topic_state(utility::normalize_topic(sensor.sensor_path));
        }
    }
}

void GatewayNode::ensure_topic_state(const std::string& camera_topic)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (topic_states_.contains(camera_topic)) {
        return;
    }

    TopicState state;
    state.stream.topic = camera_topic;
    state.stream.id = utility::make_stream_id(camera_topic);
    state.inference_sub = create_subscription<perception_interfaces::msg::InferenceResult>(
        camera_topic + "_inference",
        rclcpp::QoS(10),
        [this, camera_topic](const perception_interfaces::msg::InferenceResult::SharedPtr msg) {
            on_inference(camera_topic, msg);
        });
    state.fd_receiver = std::make_unique<ipc::FdReceiver>(
        camera_topic,
        [this, camera_topic](const ipc::FdFramePacket& packet, int dmabuf_fd) {
            on_socket_frame(camera_topic, packet, dmabuf_fd);
        },
        get_logger());
    state.fd_receiver->start();

    stream_topics_by_id_[state.stream.id] = camera_topic;
    topic_states_.emplace(camera_topic, std::move(state));
    RCLCPP_INFO(get_logger(), "Gateway stream ready: %s", camera_topic.c_str());
}

std::optional<std::string> GatewayNode::select_camera_topic_locked() const
{
    if (topic_states_.empty()) {
        return std::nullopt;
    }

    for (const auto& [topic, state] : topic_states_) {
        if (state.width > 0 && state.height > 0) {
            return topic;
        }
    }

    return topic_states_.begin()->first;
}

std::vector<GatewayNode::StreamInfo> GatewayNode::current_streams_locked() const
{
    std::vector<StreamInfo> streams;
    streams.reserve(topic_states_.size());
    for (const auto& [_, state] : topic_states_) {
        streams.push_back(state.stream);
    }
    std::sort(streams.begin(), streams.end(), [](const StreamInfo& lhs, const StreamInfo& rhs) {
        return lhs.topic < rhs.topic;
    });
    return streams;
}

std::shared_ptr<WebRtcSession> GatewayNode::create_session(
    const std::string& camera_topic,
    const std::string& session_id)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = topic_states_.find(camera_topic);
    if (it == topic_states_.end() || it->second.width == 0 || it->second.height == 0) {
        return nullptr;
    }

    auto session = std::make_shared<WebRtcSession>(
        get_logger(),
        session_id,
        camera_topic,
        it->second.stream.id,
        it->second.width,
        it->second.height,
        stun_server_,
        [this, session_id](const std::string& signal_type, const std::string& payload) {
            if (signaling_client_) {
                signaling_client_->send_signal(signal_type, session_id, payload);
            }
        },
        [this, camera_topic](const std::shared_ptr<WebRtcSession>& closed_session) {
            remove_session(camera_topic, closed_session);
        });
    it->second.sessions.push_back(session);
    return session;
}

std::shared_ptr<WebRtcSession> GatewayNode::find_session_locked(const std::string& session_id) const
{
    for (const auto& [_, state] : topic_states_) {
        for (const auto& session : state.sessions) {
            if (session && session->session_id() == session_id) {
                return session;
            }
        }
    }
    return nullptr;
}

void GatewayNode::remove_session(const std::string& camera_topic, const std::shared_ptr<WebRtcSession>& session)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = topic_states_.find(camera_topic);
    if (it == topic_states_.end()) {
        return;
    }

    auto& sessions = it->second.sessions;
    sessions.erase(
        std::remove_if(
            sessions.begin(),
            sessions.end(),
            [&session](const std::shared_ptr<WebRtcSession>& current) {
                return !current || current == session;
            }),
        sessions.end());
}

void GatewayNode::on_inference(
    const std::string& camera_topic,
    const perception_interfaces::msg::InferenceResult::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = topic_states_.find(camera_topic);
    if (it == topic_states_.end()) {
        return;
    }
    it->second.latest_inference = msg;
}

void GatewayNode::on_signaling_message(const signaling::SignalEnvelope& envelope)
{
    utility::SignalingMessage payload;
    if (!envelope.payload.empty() && !utility::parse_signaling_payload_json(envelope.payload, payload)) {
        RCLCPP_WARN(get_logger(), "Invalid signaling payload for session %s", envelope.session_id.c_str());
        return;
    }

    if (envelope.type == "offer") {
        std::shared_ptr<WebRtcSession> session;
        std::string camera_topic;
        uint32_t width = 0;
        uint32_t height = 0;
        std::string stream_id;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            session = find_session_locked(envelope.session_id);
            if (!session) {
                const auto selected_topic = select_camera_topic_locked();
                if (!selected_topic.has_value()) {
                    RCLCPP_WARN(get_logger(), "No camera topics available for signaling session %s", envelope.session_id.c_str());
                    return;
                }
                camera_topic = *selected_topic;
            } else {
                camera_topic = session->camera_topic();
            }
        }

        if (!session) {
            session = create_session(camera_topic, envelope.session_id);
            if (!session) {
                RCLCPP_WARN(get_logger(), "Camera topic %s is not ready for signaling session %s", camera_topic.c_str(), envelope.session_id.c_str());
                return;
            }
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto it = topic_states_.find(camera_topic);
            if (it != topic_states_.end()) {
                width = it->second.width;
                height = it->second.height;
                stream_id = it->second.stream.id;
            }
        }

        if (signaling_client_) {
            signaling_client_->send_signal(
                "session_ready",
                envelope.session_id,
                utility::build_session_ready_payload_json(stream_id, camera_topic, width, height));
        }
        session->handle_offer(payload.sdp);
        return;
    }

    if (envelope.type == "ice_candidate") {
        std::shared_ptr<WebRtcSession> session;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            session = find_session_locked(envelope.session_id);
        }
        if (session) {
            session->handle_remote_ice(payload.candidate, payload.sdp_mline_index);
        }
        return;
    }

    if (envelope.type == "session_close") {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& [topic, state] : topic_states_) {
            auto it = std::find_if(
                state.sessions.begin(),
                state.sessions.end(),
                [&envelope](const std::shared_ptr<WebRtcSession>& session) {
                    return session && session->session_id() == envelope.session_id;
                });
            if (it != state.sessions.end()) {
                if (*it) {
                    (*it)->shutdown();
                }
                state.sessions.erase(it);
                RCLCPP_INFO(get_logger(), "Closed signaling session %s for %s", envelope.session_id.c_str(), topic.c_str());
                break;
            }
        }
    }
}
