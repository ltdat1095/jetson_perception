#include "ipc/FdPublisher.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <stdexcept>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace ipc {

namespace {

std::string sanitize_topic_name(const std::string& topic_name) {
    std::string sanitized;
    sanitized.reserve(topic_name.size());
    for (const char ch : topic_name) {
        const bool keep =
            (ch >= 'a' && ch <= 'z') ||
            (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9');
        sanitized.push_back(keep ? ch : '_');
    }
    if (sanitized.empty()) {
        sanitized = "camera";
    }
    return sanitized;
}

} // namespace

FdPublisher::FdPublisher(const std::string& topic_name)
    : socket_path_(make_socket_path(topic_name)) {
    setup_server_socket();
}

FdPublisher::~FdPublisher() {
    close_all_clients();
    close_server();
    if (!socket_path_.empty()) {
        unlink(socket_path_.c_str());
    }
}

std::string FdPublisher::make_socket_path(const std::string& topic_name) {
    return "/tmp/jetson_perception_fd_" + sanitize_topic_name(topic_name) + ".sock";
}

void FdPublisher::setup_server_socket() {
    unlink(socket_path_.c_str());

    server_fd_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (server_fd_ < 0) {
        throw std::runtime_error("Failed to create fd bridge socket: " + std::string(std::strerror(errno)));
    }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socket_path_.c_str());

    if (bind(server_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        const std::string error = std::strerror(errno);
        close_server();
        throw std::runtime_error("Failed to bind fd bridge socket: " + error);
    }

    if (listen(server_fd_, 4) < 0) {
        const std::string error = std::strerror(errno);
        close_server();
        throw std::runtime_error("Failed to listen on fd bridge socket: " + error);
    }
}

void FdPublisher::accept_clients() {
    if (server_fd_ < 0) {
        return;
    }

    while (true) {
        const int client_fd = accept4(server_fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (client_fd >= 0) {
            client_fds_.push_back(client_fd);
            continue;
        }

        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return;
        }

        return;
    }
}

bool FdPublisher::send_frame(const NvBufSurface& surface, int dmabuf_fd, int64_t stamp_nsec) {
    if (dmabuf_fd < 0 || surface.numFilled == 0 || surface.surfaceList == nullptr) {
        return false;
    }

    accept_clients();
    if (client_fds_.empty()) {
        return false;
    }

    const NvBufSurfaceParams& params = surface.surfaceList[0];

    FdFramePacket packet{};
    packet.width = params.width;
    packet.height = params.height;
    packet.stride = params.pitch;
    packet.pixel_format = PIXEL_FORMAT_RGBA;
    packet.data_size = params.dataSize > 0
        ? static_cast<uint32_t>(params.dataSize)
        : static_cast<uint32_t>(params.pitch * params.height);
    packet.sequence = sequence_++;
    packet.stamp_nsec = stamp_nsec;
    if (NvBufSurfaceGetMapParams(&surface, 0, &packet.map_params) != 0) {
        return false;
    }

    bool sent_any = false;
    for (size_t i = 0; i < client_fds_.size();) {
        char control[CMSG_SPACE(sizeof(int))];
        std::memset(control, 0, sizeof(control));

        iovec iov{};
        iov.iov_base = &packet;
        iov.iov_len = sizeof(packet);

        msghdr msg{};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);

        cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int));
        std::memcpy(CMSG_DATA(cmsg), &dmabuf_fd, sizeof(int));

        const ssize_t sent = sendmsg(client_fds_[i], &msg, MSG_DONTWAIT | MSG_NOSIGNAL);
        if (sent == static_cast<ssize_t>(sizeof(packet))) {
            sent_any = true;
            ++i;
            continue;
        }

        if (sent < 0 &&
            (errno == EPIPE || errno == ECONNRESET || errno == ENOTCONN || errno == EBADF || errno == EINVAL)) {
            close_client(i);
            continue;
        }

        if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            ++i;
            continue;
        }

        close_client(i);
    }

    return sent_any;
}

void FdPublisher::close_client(size_t index) {
    if (index >= client_fds_.size()) {
        return;
    }
    if (client_fds_[index] >= 0) {
        close(client_fds_[index]);
    }
    client_fds_.erase(client_fds_.begin() + index);
}

void FdPublisher::close_all_clients() {
    while (!client_fds_.empty()) {
        close_client(client_fds_.size() - 1);
    }
}

void FdPublisher::close_server() {
    if (server_fd_ >= 0) {
        close(server_fd_);
        server_fd_ = -1;
    }
}

} // namespace ipc
