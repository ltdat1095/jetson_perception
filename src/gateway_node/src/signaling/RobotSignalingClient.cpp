#include "signaling/RobotSignalingClient.hpp"

#include <chrono>
#include <utility>

#include <grpcpp/impl/rpc_method.h>
#include <rclcpp/rclcpp.hpp>

#include "utility/Utils.hpp"

namespace signaling {

class RobotSignalingClient::Stub {
public:
    explicit Stub(std::shared_ptr<grpc::ChannelInterface> channel)
        : channel_(std::move(channel)),
          connect_method_(
              "/robot.v1.RobotSignalingService/Connect",
              grpc::internal::RpcMethod::BIDI_STREAMING,
              channel_)
    {
    }

    std::unique_ptr<grpc::ClientReaderWriter<grpc::ByteBuffer, grpc::ByteBuffer>>
    Connect(grpc::ClientContext* context)
    {
        return std::unique_ptr<grpc::ClientReaderWriter<grpc::ByteBuffer, grpc::ByteBuffer>>(
            grpc::internal::ClientReaderWriterFactory<grpc::ByteBuffer, grpc::ByteBuffer>::Create(
                channel_.get(),
                connect_method_,
                context));
    }

private:
    std::shared_ptr<grpc::ChannelInterface> channel_;
    grpc::internal::RpcMethod connect_method_;
};

RobotSignalingClient::RobotSignalingClient(
    rclcpp::Logger logger,
    std::string server_address,
    std::string robot_id,
    MessageHandler message_handler)
    : logger_(std::move(logger)),
      server_address_(std::move(server_address)),
      robot_id_(std::move(robot_id)),
      message_handler_(std::move(message_handler))
{
}

RobotSignalingClient::~RobotSignalingClient()
{
    stop();
}

void RobotSignalingClient::start()
{
    if (running_.exchange(true)) {
        return;
    }
    worker_thread_ = std::thread(&RobotSignalingClient::worker_loop, this);
}

void RobotSignalingClient::stop()
{
    if (!running_.exchange(false)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        disconnect_locked();
    }

    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
}

bool RobotSignalingClient::send_signal(const std::string& type, const std::string& session_id, const std::string& payload)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stream_) {
        return false;
    }

    const auto message = utility::encode_wire_message({type, session_id, robot_id_, payload});
    grpc::ByteBuffer buffer = utility::to_byte_buffer(message);
    if (!stream_->Write(buffer)) {
        disconnect_locked();
        return false;
    }
    return true;
}

void RobotSignalingClient::worker_loop()
{
    while (running_.load()) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connect_locked()) {
                RCLCPP_WARN(logger_, "Failed to connect robot signaling client to %s", server_address_.c_str());
            }
        }

        std::unique_lock<std::mutex> lock(mutex_);
        if (!stream_) {
            lock.unlock();
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }

        auto* stream = stream_.get();
        lock.unlock();

        grpc::ByteBuffer buffer;
        while (running_.load() && stream->Read(&buffer)) {
            std::string wire_payload;
            utility::WireMessage message;
            if (!utility::from_byte_buffer(buffer, wire_payload) ||
                !utility::decode_wire_message(wire_payload, message)) {
                RCLCPP_WARN(logger_, "Failed to decode robot signaling message");
                buffer.Clear();
                continue;
            }

            if (message_handler_) {
                message_handler_({message.type, message.session_id, message.payload});
            }
            buffer.Clear();
        }

        lock.lock();
        disconnect_locked();
        lock.unlock();

        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
}

bool RobotSignalingClient::connect_locked()
{
    disconnect_locked();

    channel_ = grpc::CreateChannel(server_address_, grpc::InsecureChannelCredentials());
    stub_ = std::make_unique<Stub>(channel_);
    context_ = std::make_unique<grpc::ClientContext>();
    stream_ = stub_->Connect(context_.get());
    if (!stream_) {
        disconnect_locked();
        return false;
    }

    const auto register_message = utility::encode_wire_message({"", "", robot_id_, ""});
    grpc::ByteBuffer register_buffer = utility::to_byte_buffer(register_message);
    if (!stream_->Write(register_buffer)) {
        disconnect_locked();
        return false;
    }

    RCLCPP_INFO(
        logger_,
        "Connected robot signaling client to %s as %s",
        server_address_.c_str(),
        robot_id_.c_str());
    return true;
}

void RobotSignalingClient::disconnect_locked()
{
    if (context_) {
        context_->TryCancel();
    }
    if (stream_) {
        stream_->WritesDone();
        const grpc::Status status = stream_->Finish();
        if (!status.ok() && running_.load()) {
            RCLCPP_WARN(logger_, "Robot signaling stream closed: %s", status.error_message().c_str());
        }
        stream_.reset();
    }
    context_.reset();
    stub_.reset();
    channel_.reset();
}

} // namespace signaling
