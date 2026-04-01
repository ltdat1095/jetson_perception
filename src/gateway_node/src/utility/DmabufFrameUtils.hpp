#ifndef GATEWAY_NODE_UTILITY_DMABUF_FRAME_UTILS_HPP
#define GATEWAY_NODE_UTILITY_DMABUF_FRAME_UTILS_HPP

#include <cstdint>
#include <optional>
#include <vector>

#include "ipc/FdReceiver.hpp"

namespace utility {

struct ImportedRgbFrame {
    uint32_t width = 0;
    uint32_t height = 0;
    std::vector<uint8_t> rgb;
};

std::optional<ImportedRgbFrame> import_dmabuf_to_rgb(const ipc::FdFramePacket& packet, int dmabuf_fd);

} // namespace utility

#endif
