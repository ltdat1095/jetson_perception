#include "utility/Utils.hpp"

#include <cctype>
#include <cstdint>
#include <random>
#include <vector>

#include <grpcpp/support/slice.h>
#include <nlohmann/json.hpp>

namespace utility {
namespace {

void append_varint(std::string& out, uint64_t value)
{
    while (value >= 0x80U) {
        out.push_back(static_cast<char>((value & 0x7fU) | 0x80U));
        value >>= 7U;
    }
    out.push_back(static_cast<char>(value));
}

void append_length_delimited(std::string& out, uint32_t field_number, const std::string& value)
{
    if (value.empty()) {
        return;
    }

    append_varint(out, (static_cast<uint64_t>(field_number) << 3U) | 2U);
    append_varint(out, value.size());
    out.append(value);
}

bool read_varint(const std::string& input, size_t& offset, uint64_t& value)
{
    value = 0;
    int shift = 0;
    while (offset < input.size() && shift < 64) {
        const uint8_t byte = static_cast<uint8_t>(input[offset++]);
        value |= static_cast<uint64_t>(byte & 0x7fU) << shift;
        if ((byte & 0x80U) == 0U) {
            return true;
        }
        shift += 7;
    }
    return false;
}

bool skip_field(const std::string& input, size_t& offset, uint64_t wire_type)
{
    if (wire_type == 0U) {
        uint64_t ignored = 0;
        return read_varint(input, offset, ignored);
    }

    if (wire_type == 2U) {
        uint64_t length = 0;
        if (!read_varint(input, offset, length) || offset + length > input.size()) {
            return false;
        }
        offset += static_cast<size_t>(length);
        return true;
    }

    return false;
}

} // namespace

std::string normalize_topic(const std::string& topic_name)
{
    if (topic_name.empty() || topic_name.front() == '/') {
        return topic_name;
    }
    return "/" + topic_name;
}

std::string make_stream_id(const std::string& topic_name)
{
    std::string id;
    id.reserve(topic_name.size());
    for (const char ch : topic_name) {
        if (std::isalnum(static_cast<unsigned char>(ch))) {
            id.push_back(ch);
        } else {
            id.push_back('_');
        }
    }
    return id.empty() ? "camera" : id;
}

std::string make_session_id()
{
    static thread_local std::mt19937_64 generator(std::random_device{}());
    static constexpr char kHex[] = "0123456789abcdef";

    std::string id(16, '0');
    for (char& ch : id) {
        ch = kHex[generator() & 0x0fU];
    }
    return id;
}

std::string encode_wire_message(const WireMessage& message)
{
    std::string out;
    append_length_delimited(out, 1, message.type);
    append_length_delimited(out, 2, message.session_id);
    append_length_delimited(out, 3, message.robot_id);
    append_length_delimited(out, 4, message.payload);
    return out;
}

bool decode_wire_message(const std::string& input, WireMessage& message)
{
    size_t offset = 0;
    while (offset < input.size()) {
        uint64_t key = 0;
        if (!read_varint(input, offset, key)) {
            return false;
        }

        const uint64_t field_number = key >> 3U;
        const uint64_t wire_type = key & 0x07U;
        if (wire_type != 2U) {
            if (!skip_field(input, offset, wire_type)) {
                return false;
            }
            continue;
        }

        uint64_t length = 0;
        if (!read_varint(input, offset, length) || offset + length > input.size()) {
            return false;
        }
        const std::string value = input.substr(offset, static_cast<size_t>(length));
        offset += static_cast<size_t>(length);

        switch (field_number) {
        case 1:
            message.type = value;
            break;
        case 2:
            message.session_id = value;
            break;
        case 3:
            message.robot_id = value;
            break;
        case 4:
            message.payload = value;
            break;
        default:
            break;
        }
    }
    return true;
}

grpc::ByteBuffer to_byte_buffer(const std::string& payload)
{
    grpc::Slice slice(payload.data(), payload.size());
    return grpc::ByteBuffer(&slice, 1);
}

bool from_byte_buffer(const grpc::ByteBuffer& buffer, std::string& payload)
{
    std::vector<grpc::Slice> slices;
    if (!buffer.Dump(&slices).ok()) {
        return false;
    }

    payload.clear();
    for (const auto& slice : slices) {
        payload.append(reinterpret_cast<const char*>(slice.begin()), slice.size());
    }
    return true;
}

std::string build_streams_json(const std::vector<StreamDescriptor>& streams)
{
    nlohmann::json payload;
    payload["streams"] = nlohmann::json::array();
    for (const auto& stream : streams) {
        payload["streams"].push_back({
            {"id", stream.id},
            {"topic", stream.topic},
        });
    }
    return payload.dump();
}

std::string build_session_ready_payload_json(
    const std::string& stream_id,
    const std::string& camera_topic,
    uint32_t width,
    uint32_t height)
{
    return nlohmann::json({
        {"streamId", stream_id},
        {"cameraTopic", camera_topic},
        {"width", width},
        {"height", height},
    }).dump();
}

std::string build_answer_payload_json(const std::string& sdp)
{
    return nlohmann::json({
        {"type", "answer"},
        {"sdp", sdp},
    }).dump();
}

std::string build_ice_payload_json(const std::string& candidate, guint mline_index)
{
    return nlohmann::json({
        {"candidate", candidate},
        {"sdpMLineIndex", mline_index},
    }).dump();
}

bool parse_signaling_payload_json(const std::string& payload, SignalingMessage& message)
{
    try {
        const auto json = nlohmann::json::parse(payload);
        message.sdp = json.value("sdp", "");
        message.candidate = json.value("candidate", "");
        message.sdp_mline_index = json.value("sdpMLineIndex", 0U);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

void set_cors_headers(SoupServerMessage* msg)
{
    SoupMessageHeaders* headers = soup_server_message_get_response_headers(msg);
    soup_message_headers_replace(headers, "Access-Control-Allow-Origin", "*");
    soup_message_headers_replace(headers, "Access-Control-Allow-Methods", "GET, OPTIONS");
    soup_message_headers_replace(headers, "Access-Control-Allow-Headers", "Content-Type");
}

void set_response(SoupServerMessage* msg, guint status, const char* content_type, const std::string& body)
{
    set_cors_headers(msg);
    soup_server_message_set_status(msg, status, nullptr);
    soup_server_message_set_response(msg, content_type, SOUP_MEMORY_COPY, body.data(), body.size());
}

} // namespace utility
