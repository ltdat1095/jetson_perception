#ifndef GATEWAY_NODE_UTILITY_UTILS_HPP
#define GATEWAY_NODE_UTILITY_UTILS_HPP

#include <string>
#include <vector>

#include <grpcpp/support/byte_buffer.h>
#include <libsoup/soup.h>

namespace utility {

struct StreamDescriptor {
    std::string id;
    std::string topic;
};

struct SignalingMessage {
    std::string sdp;
    std::string candidate;
    guint sdp_mline_index = 0;
};

struct WireMessage {
    std::string type;
    std::string session_id;
    std::string robot_id;
    std::string payload;
};

std::string normalize_topic(const std::string& topic_name);
std::string make_stream_id(const std::string& topic_name);
std::string make_session_id();

std::string encode_wire_message(const WireMessage& message);
bool decode_wire_message(const std::string& input, WireMessage& message);
grpc::ByteBuffer to_byte_buffer(const std::string& payload);
bool from_byte_buffer(const grpc::ByteBuffer& buffer, std::string& payload);

std::string build_streams_json(const std::vector<StreamDescriptor>& streams);
std::string build_session_ready_payload_json(
    const std::string& stream_id,
    const std::string& camera_topic,
    uint32_t width,
    uint32_t height);
std::string build_answer_payload_json(const std::string& sdp);
std::string build_ice_payload_json(const std::string& candidate, guint mline_index);
bool parse_signaling_payload_json(const std::string& payload, SignalingMessage& message);

void set_cors_headers(SoupServerMessage* msg);
void set_response(SoupServerMessage* msg, guint status, const char* content_type, const std::string& body);

} // namespace utility

#endif
