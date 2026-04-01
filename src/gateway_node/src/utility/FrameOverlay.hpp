#ifndef GATEWAY_NODE_UTILITY_FRAME_OVERLAY_HPP
#define GATEWAY_NODE_UTILITY_FRAME_OVERLAY_HPP

#include <cstdint>
#include <vector>

#include <perception_interfaces/msg/inference_result.hpp>

namespace utility {

void overlay_inference(
    std::vector<uint8_t>& rgb,
    uint32_t frame_width,
    uint32_t frame_height,
    const perception_interfaces::msg::InferenceResult& inference);

} // namespace utility

#endif
