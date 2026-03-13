#ifndef INFERENCE_NODE_IPC_FD_RECEIVER_HPP
#define INFERENCE_NODE_IPC_FD_RECEIVER_HPP

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

#include <nvbufsurface.h>
#include <rclcpp/logger.hpp>

namespace ipc {

struct FdFramePacket {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    uint32_t pixel_format = 0;
    uint32_t data_size = 0;
    uint64_t sequence = 0;
    int64_t stamp_nsec = 0;
    NvBufSurfaceMapParams map_params{};
};

class FdReceiver {
public:
    static constexpr uint32_t PIXEL_FORMAT_RGBA = 1;
    using FrameHandler = std::function<void(const FdFramePacket&, int)>;

    FdReceiver(const std::string& topic_name, FrameHandler handler, rclcpp::Logger logger);
    ~FdReceiver();

    FdReceiver(const FdReceiver&) = delete;
    FdReceiver& operator=(const FdReceiver&) = delete;

    void start();
    void stop();

private:
    static std::string make_socket_path(const std::string& topic_name);

    bool connect_socket();
    void close_socket();
    void worker_loop();

    std::string socket_path_;
    FrameHandler handler_;
    rclcpp::Logger logger_;
    int socket_fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread worker_thread_;
};

} // namespace ipc

#endif // INFERENCE_NODE_IPC_FD_RECEIVER_HPP
