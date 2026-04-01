#include "DebugNode.hpp"

#include <algorithm>
#include <cstring>
#include <unistd.h>

#include <opencv2/imgproc.hpp>
#include <nvbufsurface.h>

namespace {
constexpr int kBoxThickness = 2;
constexpr int kTextBaselineOffset = 8;
constexpr int kTextPadding = 4;
constexpr double kFontScale = 0.6;
const cv::Scalar kBoxColor(0, 255, 0, 255);
const cv::Scalar kTextColor(255, 255, 255, 255);
const cv::Scalar kTextBgColor(0, 128, 0, 255);
}

DebugNode::DebugNode()
    : Node("debug_node")
{
    sensor_list_sub_ = create_subscription<perception_interfaces::msg::SensorList>(
        "/sensor_list",
        rclcpp::QoS(10),
        [this](const perception_interfaces::msg::SensorList::SharedPtr msg) {
            on_sensor_list(msg);
        });

    RCLCPP_INFO(get_logger(), "debug_node started");
}

DebugNode::~DebugNode()
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [_, state] : topic_states_) {
        if (state.fd_receiver) {
            state.fd_receiver->stop();
        }
    }
}

std::string DebugNode::normalize_topic(const std::string& topic_name)
{
    if (topic_name.empty()) {
        return topic_name;
    }
    if (topic_name.front() == '/') {
        return topic_name;
    }
    return "/" + topic_name;
}

std::string DebugNode::annotated_topic_name(const std::string& camera_topic)
{
    return camera_topic + "_annotated";
}

void DebugNode::on_sensor_list(const perception_interfaces::msg::SensorList::SharedPtr msg)
{
    for (const auto& sensor : msg->sensors) {
        if (sensor.sensor_path.empty()) {
            continue;
        }
        ensure_topic_state(normalize_topic(sensor.sensor_path));
    }
}

void DebugNode::ensure_topic_state(const std::string& camera_topic)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (topic_states_.find(camera_topic) != topic_states_.end()) {
        return;
    }

    TopicState state;
    state.raw_image_pub = create_publisher<sensor_msgs::msg::Image>(camera_topic, 10);
    state.annotated_image_pub = create_publisher<sensor_msgs::msg::Image>(annotated_topic_name(camera_topic), 10);
    state.inference_sub = create_subscription<perception_interfaces::msg::InferenceResult>(
        camera_topic + "_inference",
        rclcpp::QoS(10),
        [this, camera_topic](const perception_interfaces::msg::InferenceResult::SharedPtr msg) {
            on_inference(camera_topic, msg);
        });
    state.fd_receiver = std::make_unique<ipc::FdReceiver>(
        camera_topic,
        [this, camera_topic](const ipc::FdFramePacket& packet, int dmabuf_fd) {
            on_socket_frame(camera_topic, packet, dmabuf_fd);
        },
        get_logger());
    state.fd_receiver->start();

    topic_states_.emplace(camera_topic, std::move(state));
    RCLCPP_INFO(
        get_logger(),
        "Reading %s from FD bridge and %s, publishing raw %s and annotated %s",
        camera_topic.c_str(),
        (camera_topic + "_inference").c_str(),
        camera_topic.c_str(),
        annotated_topic_name(camera_topic).c_str());
}

void DebugNode::trim_pending_locked(TopicState& state)
{
    while (state.pending_images.size() > kMaxPendingFrames) {
        state.pending_images.erase(state.pending_images.begin());
    }
    while (state.pending_inference.size() > kMaxPendingFrames) {
        state.pending_inference.erase(state.pending_inference.begin());
    }
}

void DebugNode::try_publish_matched_locked(const std::string& camera_topic, TopicState& state, uint64_t sequence)
{
    auto image_it = state.pending_images.find(sequence);
    auto inf_it = state.pending_inference.find(sequence);
    if (image_it == state.pending_images.end() || inf_it == state.pending_inference.end() || !state.annotated_image_pub) {
        return;
    }

    auto image_msg = std::move(image_it->second);
    auto inference = inf_it->second;
    state.pending_images.erase(image_it);
    state.pending_inference.erase(inf_it);

    cv::Mat rgb(
        static_cast<int>(image_msg.height),
        static_cast<int>(image_msg.width),
        CV_8UC3,
        image_msg.data.data(),
        image_msg.step);
    cv::Mat annotated = rgb.clone();
    draw_overlays(annotated, inference);

    sensor_msgs::msg::Image out;
    out.header = image_msg.header;
    out.header.frame_id = camera_topic;
    out.height = static_cast<uint32_t>(annotated.rows);
    out.width = static_cast<uint32_t>(annotated.cols);
    out.encoding = "rgb8";
    out.is_bigendian = false;
    out.step = static_cast<sensor_msgs::msg::Image::_step_type>(annotated.cols * annotated.elemSize());
    out.data.assign(annotated.datastart, annotated.dataend);
    state.annotated_image_pub->publish(out);
}

void DebugNode::on_inference(
    const std::string& camera_topic,
    const perception_interfaces::msg::InferenceResult::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = topic_states_.find(camera_topic);
    if (it == topic_states_.end()) {
        return;
    }

    it->second.pending_inference[msg->sequence] = msg;
    trim_pending_locked(it->second);
    try_publish_matched_locked(camera_topic, it->second, msg->sequence);
}

void DebugNode::draw_overlays(
    cv::Mat& frame,
    const perception_interfaces::msg::InferenceResult::SharedPtr& inference)
{
    if (!inference) {
        return;
    }

    for (const auto& object : inference->objects) {
        const int x = static_cast<int>(object.x_min);
        const int y = static_cast<int>(object.y_min);
        const int w = static_cast<int>(object.width);
        const int h = static_cast<int>(object.height);

        cv::rectangle(frame, cv::Rect(x, y, w, h), kBoxColor, kBoxThickness);

        const std::string label = object.class_name + " " + cv::format("%.2f", object.confidence);
        int baseline = 0;
        const cv::Size text_size = cv::getTextSize(
            label,
            cv::FONT_HERSHEY_SIMPLEX,
            kFontScale,
            1,
            &baseline);

        const int text_x = std::max(0, x);
        const int text_y = std::max(text_size.height + kTextPadding, y - kTextBaselineOffset);
        const cv::Rect bg_rect(
            text_x,
            text_y - text_size.height - kTextPadding,
            text_size.width + (2 * kTextPadding),
            text_size.height + (2 * kTextPadding));

        cv::rectangle(frame, bg_rect, kTextBgColor, cv::FILLED);
        cv::putText(
            frame,
            label,
            cv::Point(text_x + kTextPadding, text_y - kTextPadding),
            cv::FONT_HERSHEY_SIMPLEX,
            kFontScale,
            kTextColor,
            1,
            cv::LINE_AA);
    }
}

void DebugNode::on_socket_frame(
    const std::string& camera_topic,
    const ipc::FdFramePacket& packet,
    int dmabuf_fd)
{
    NvBufSurface* surface = nullptr;
    auto map_params = packet.map_params;
    map_params.fd = static_cast<uint64_t>(dmabuf_fd);
    if (NvBufSurfaceImport(&surface, &map_params) != 0 || !surface) {
        close(dmabuf_fd);
        return;
    }

    if (surface->batchSize == 0) {
        surface->batchSize = 1;
    }
    surface->numFilled = 1;

    if (NvBufSurfaceMap(surface, 0, 0, NVBUF_MAP_READ) != 0) {
        NvBufSurfaceDestroy(surface);
        close(dmabuf_fd);
        return;
    }
    if (NvBufSurfaceSyncForCpu(surface, 0, 0) != 0) {
        NvBufSurfaceUnMap(surface, 0, 0);
        NvBufSurfaceDestroy(surface);
        close(dmabuf_fd);
        return;
    }

    NvBufSurfaceParams& params = surface->surfaceList[0];
    if (!params.mappedAddr.addr[0]) {
        NvBufSurfaceUnMap(surface, 0, 0);
        NvBufSurfaceDestroy(surface);
        close(dmabuf_fd);
        return;
    }

    sensor_msgs::msg::Image msg;
    msg.header.stamp.sec = static_cast<int32_t>(packet.stamp_nsec / 1000000000LL);
    msg.header.stamp.nanosec = static_cast<uint32_t>(packet.stamp_nsec % 1000000000LL);
    msg.header.frame_id = camera_topic;
    msg.height = params.height;
    msg.width = params.width;
    msg.encoding = "rgb8";
    msg.is_bigendian = false;
    msg.step = params.width * 3;
    msg.data.resize(static_cast<size_t>(msg.step) * msg.height);

    const auto* rgba = static_cast<const uint8_t*>(params.mappedAddr.addr[0]);
    for (uint32_t y = 0; y < params.height; ++y) {
        const uint8_t* src_row = rgba + (static_cast<size_t>(y) * params.pitch);
        uint8_t* dst_row = msg.data.data() + (static_cast<size_t>(y) * msg.step);
        for (uint32_t x = 0; x < params.width; ++x) {
            dst_row[x * 3 + 0] = src_row[x * 4 + 0];
            dst_row[x * 3 + 1] = src_row[x * 4 + 1];
            dst_row[x * 3 + 2] = src_row[x * 4 + 2];
        }
    }

    NvBufSurfaceUnMap(surface, 0, 0);
    NvBufSurfaceDestroy(surface);
    close(dmabuf_fd);

    TopicState* state = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = topic_states_.find(camera_topic);
        if (it == topic_states_.end()) {
            return;
        }

        state = &it->second;
        if (state->raw_image_pub) {
            state->raw_image_pub->publish(msg);
        }

        state->pending_images[packet.sequence] = std::move(msg);
        trim_pending_locked(*state);
        try_publish_matched_locked(camera_topic, *state, packet.sequence);
    }
}
