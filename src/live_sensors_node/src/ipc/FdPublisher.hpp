#ifndef LIVE_SENSORS_NODE_IPC_FD_PUBLISHER_HPP
#define LIVE_SENSORS_NODE_IPC_FD_PUBLISHER_HPP

#include <cstdint>
#include <string>
#include <vector>

#include <nvbufsurface.h>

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

class FdPublisher {
public:
    static constexpr uint32_t PIXEL_FORMAT_RGBA = 1;

    explicit FdPublisher(const std::string& topic_name);
    ~FdPublisher();

    FdPublisher(const FdPublisher&) = delete;
    FdPublisher& operator=(const FdPublisher&) = delete;

    bool send_frame(const NvBufSurface& surface, int dmabuf_fd, int64_t stamp_nsec);
    const std::string& socket_path() const { return socket_path_; }

private:
    static std::string make_socket_path(const std::string& topic_name);

    void setup_server_socket();
    void accept_clients();
    void close_client(size_t index);
    void close_all_clients();
    void close_server();

    std::string socket_path_;
    int server_fd_ = -1;
    std::vector<int> client_fds_;
    uint64_t sequence_ = 0;
};

} // namespace ipc

#endif // LIVE_SENSORS_NODE_IPC_FD_PUBLISHER_HPP
