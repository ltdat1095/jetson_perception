#include "ipc/FdReceiver.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>

#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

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

FdReceiver::FdReceiver(const std::string& topic_name, FrameHandler handler, rclcpp::Logger logger)
    : socket_path_(make_socket_path(topic_name)),
      handler_(std::move(handler)),
      logger_(std::move(logger)) {
}

FdReceiver::~FdReceiver() {
    stop();
}

std::string FdReceiver::make_socket_path(const std::string& topic_name) {
    return "/tmp/jetson_perception_fd_" + sanitize_topic_name(topic_name) + ".sock";
}

void FdReceiver::start() {
    if (running_.exchange(true)) {
        return;
    }
    worker_thread_ = std::thread(&FdReceiver::worker_loop, this);
}

void FdReceiver::stop() {
    if (!running_.exchange(false)) {
        return;
    }

    close_socket();

    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
}

bool FdReceiver::connect_socket() {
    close_socket();

    socket_fd_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (socket_fd_ < 0) {
        RCLCPP_WARN(logger_, "Failed to create FD bridge socket: %s", std::strerror(errno));
        return false;
    }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", socket_path_.c_str());

    if (connect(socket_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        close_socket();
        return false;
    }

    RCLCPP_INFO(logger_, "Connected FD bridge: %s", socket_path_.c_str());
    return true;
}

void FdReceiver::close_socket() {
    if (socket_fd_ >= 0) {
        close(socket_fd_);
        socket_fd_ = -1;
    }
}

void FdReceiver::worker_loop() {
    while (running_.load()) {
        if (socket_fd_ < 0 && !connect_socket()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            continue;
        }

        pollfd pfd{};
        pfd.fd = socket_fd_;
        pfd.events = POLLIN;

        const int poll_result = poll(&pfd, 1, 500);
        if (!running_.load()) {
            break;
        }
        if (poll_result <= 0) {
            continue;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            close_socket();
            continue;
        }

        FdFramePacket packet{};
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

        const ssize_t received = recvmsg(socket_fd_, &msg, 0);
        if (received <= 0) {
            close_socket();
            continue;
        }
        if (received != static_cast<ssize_t>(sizeof(packet))) {
            continue;
        }

        int received_fd = -1;
        for (cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
            if (cmsg->cmsg_level == SOL_SOCKET &&
                cmsg->cmsg_type == SCM_RIGHTS &&
                cmsg->cmsg_len >= CMSG_LEN(sizeof(int))) {
                std::memcpy(&received_fd, CMSG_DATA(cmsg), sizeof(int));
                break;
            }
        }

        if (received_fd < 0) {
            continue;
        }

        handler_(packet, received_fd);
    }
}

} // namespace ipc
