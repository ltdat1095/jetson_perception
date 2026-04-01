#ifndef GATEWAY_NODE_SIGNALING_ROBOT_SIGNALING_CLIENT_HPP
#define GATEWAY_NODE_SIGNALING_ROBOT_SIGNALING_CLIENT_HPP

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <grpcpp/generic/generic_stub.h>
#include <grpcpp/channel.h>
#include <grpcpp/client_context.h>
#include <grpcpp/create_channel.h>
#include <grpcpp/security/credentials.h>
#include <grpcpp/support/status.h>
#include <grpcpp/support/sync_stream.h>
#include <rclcpp/logger.hpp>

namespace signaling {

struct SignalEnvelope {
    std::string type;
    std::string session_id;
    std::string payload;
};

class RobotSignalingClient {
public:
    using MessageHandler = std::function<void(const SignalEnvelope&)>;

    RobotSignalingClient(
        rclcpp::Logger logger,
        std::string server_address,
        std::string robot_id,
        MessageHandler message_handler);
    ~RobotSignalingClient();

    RobotSignalingClient(const RobotSignalingClient&) = delete;
    RobotSignalingClient& operator=(const RobotSignalingClient&) = delete;

    void start();
    void stop();
    bool send_signal(const std::string& type, const std::string& session_id, const std::string& payload);

private:
    class Stub;

    void worker_loop();
    bool connect_locked();
    void disconnect_locked();

    rclcpp::Logger logger_;
    std::string server_address_;
    std::string robot_id_;
    MessageHandler message_handler_;

    std::mutex mutex_;
    std::shared_ptr<grpc::Channel> channel_;
    std::unique_ptr<Stub> stub_;
    std::unique_ptr<grpc::ClientContext> context_;
    std::unique_ptr<grpc::ClientReaderWriter<grpc::ByteBuffer, grpc::ByteBuffer>> stream_;

    std::atomic<bool> running_{false};
    std::thread worker_thread_;
};

} // namespace signaling

#endif
