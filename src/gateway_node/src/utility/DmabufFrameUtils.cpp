#include "utility/DmabufFrameUtils.hpp"

#include <nvbufsurface.h>
#include <unistd.h>

namespace utility {

std::optional<ImportedRgbFrame> import_dmabuf_to_rgb(const ipc::FdFramePacket& packet, int dmabuf_fd)
{
    NvBufSurface* surface = nullptr;
    auto map_params = packet.map_params;
    map_params.fd = static_cast<uint64_t>(dmabuf_fd);
    if (NvBufSurfaceImport(&surface, &map_params) != 0 || !surface) {
        close(dmabuf_fd);
        return std::nullopt;
    }

    if (surface->batchSize == 0) {
        surface->batchSize = 1;
    }
    surface->numFilled = 1;

    if (NvBufSurfaceMap(surface, 0, 0, NVBUF_MAP_READ) != 0) {
        NvBufSurfaceDestroy(surface);
        close(dmabuf_fd);
        return std::nullopt;
    }
    if (NvBufSurfaceSyncForCpu(surface, 0, 0) != 0) {
        NvBufSurfaceUnMap(surface, 0, 0);
        NvBufSurfaceDestroy(surface);
        close(dmabuf_fd);
        return std::nullopt;
    }

    ImportedRgbFrame frame;
    NvBufSurfaceParams& params = surface->surfaceList[0];
    frame.width = params.width;
    frame.height = params.height;
    frame.rgb.resize(static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height) * 3);

    if (params.mappedAddr.addr[0] != nullptr) {
        const auto* rgba = static_cast<const uint8_t*>(params.mappedAddr.addr[0]);
        for (uint32_t y = 0; y < frame.height; ++y) {
            const uint8_t* src_row = rgba + (static_cast<size_t>(y) * params.pitch);
            uint8_t* dst_row = frame.rgb.data() + (static_cast<size_t>(y) * frame.width * 3);
            for (uint32_t x = 0; x < frame.width; ++x) {
                dst_row[x * 3 + 0] = src_row[x * 4 + 0];
                dst_row[x * 3 + 1] = src_row[x * 4 + 1];
                dst_row[x * 3 + 2] = src_row[x * 4 + 2];
            }
        }
    }

    NvBufSurfaceUnMap(surface, 0, 0);
    NvBufSurfaceDestroy(surface);
    close(dmabuf_fd);
    return frame;
}

} // namespace utility
