#include "utility/FrameOverlay.hpp"

#include <algorithm>

namespace utility {
namespace {

void draw_horizontal_line(
    std::vector<uint8_t>& rgb,
    uint32_t frame_width,
    uint32_t frame_height,
    uint32_t x0,
    uint32_t x1,
    uint32_t y,
    uint8_t r,
    uint8_t g,
    uint8_t b)
{
    if (y >= frame_height || frame_width == 0 || frame_height == 0) {
        return;
    }

    x0 = std::min(x0, frame_width - 1);
    x1 = std::min(x1, frame_width - 1);
    if (x1 < x0) {
        std::swap(x0, x1);
    }

    for (uint32_t x = x0; x <= x1; ++x) {
        const size_t index = (static_cast<size_t>(y) * frame_width + x) * 3;
        rgb[index + 0] = r;
        rgb[index + 1] = g;
        rgb[index + 2] = b;
    }
}

void draw_vertical_line(
    std::vector<uint8_t>& rgb,
    uint32_t frame_width,
    uint32_t frame_height,
    uint32_t x,
    uint32_t y0,
    uint32_t y1,
    uint8_t r,
    uint8_t g,
    uint8_t b)
{
    if (x >= frame_width || frame_width == 0 || frame_height == 0) {
        return;
    }

    y0 = std::min(y0, frame_height - 1);
    y1 = std::min(y1, frame_height - 1);
    if (y1 < y0) {
        std::swap(y0, y1);
    }

    for (uint32_t y = y0; y <= y1; ++y) {
        const size_t index = (static_cast<size_t>(y) * frame_width + x) * 3;
        rgb[index + 0] = r;
        rgb[index + 1] = g;
        rgb[index + 2] = b;
    }
}

void draw_box(
    std::vector<uint8_t>& rgb,
    uint32_t frame_width,
    uint32_t frame_height,
    uint32_t x,
    uint32_t y,
    uint32_t width,
    uint32_t height)
{
    if (frame_width == 0 || frame_height == 0 || width == 0 || height == 0) {
        return;
    }

    const uint32_t x0 = std::min(x, frame_width - 1);
    const uint32_t y0 = std::min(y, frame_height - 1);
    const uint32_t x1 = std::min(x0 + width - 1, frame_width - 1);
    const uint32_t y1 = std::min(y0 + height - 1, frame_height - 1);
    constexpr uint8_t kRed = 0;
    constexpr uint8_t kGreen = 255;
    constexpr uint8_t kBlue = 0;
    constexpr uint32_t kThickness = 3;

    for (uint32_t offset = 0; offset < kThickness; ++offset) {
        draw_horizontal_line(
            rgb,
            frame_width,
            frame_height,
            x0,
            x1,
            std::min(y0 + offset, frame_height - 1),
            kRed,
            kGreen,
            kBlue);
        draw_horizontal_line(
            rgb,
            frame_width,
            frame_height,
            x0,
            x1,
            y1 >= offset ? y1 - offset : y1,
            kRed,
            kGreen,
            kBlue);
        draw_vertical_line(
            rgb,
            frame_width,
            frame_height,
            std::min(x0 + offset, frame_width - 1),
            y0,
            y1,
            kRed,
            kGreen,
            kBlue);
        draw_vertical_line(
            rgb,
            frame_width,
            frame_height,
            x1 >= offset ? x1 - offset : x1,
            y0,
            y1,
            kRed,
            kGreen,
            kBlue);
    }
}

} // namespace

void overlay_inference(
    std::vector<uint8_t>& rgb,
    uint32_t frame_width,
    uint32_t frame_height,
    const perception_interfaces::msg::InferenceResult& inference)
{
    const uint32_t source_width = inference.width == 0 ? frame_width : inference.width;
    const uint32_t source_height = inference.height == 0 ? frame_height : inference.height;
    if (source_width == 0 || source_height == 0) {
        return;
    }

    for (const auto& object : inference.objects) {
        const uint32_t x = static_cast<uint32_t>(
            (static_cast<uint64_t>(object.x_min) * frame_width) / source_width);
        const uint32_t y = static_cast<uint32_t>(
            (static_cast<uint64_t>(object.y_min) * frame_height) / source_height);
        const uint32_t width = std::max<uint32_t>(
            1U,
            static_cast<uint32_t>((static_cast<uint64_t>(object.width) * frame_width) / source_width));
        const uint32_t height = std::max<uint32_t>(
            1U,
            static_cast<uint32_t>((static_cast<uint64_t>(object.height) * frame_height) / source_height));
        draw_box(rgb, frame_width, frame_height, x, y, width, height);
    }
}

} // namespace utility
