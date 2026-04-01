#include "gateway/GatewayNode.hpp"

#include <cstring>
#include <stdexcept>

#include "utility/Utils.hpp"

namespace {
constexpr int kHttpOk = 200;
constexpr int kHttpMethodNotAllowed = 405;
}

void GatewayNode::start_gateway()
{
    if (!gst_initialized_.exchange(true)) {
        gst_init(nullptr, nullptr);
    }

    glib_context_ = g_main_context_new();
    glib_loop_ = g_main_loop_new(glib_context_, FALSE);
    g_main_context_push_thread_default(glib_context_);

    soup_server_ = soup_server_new("server-header", "jetson-perception-gateway", nullptr);
    register_http_handlers();

    GError* error = nullptr;
    g_autoptr(GInetAddress) inet_address = g_inet_address_new_from_string(kBindAddress);
    if (!inet_address) {
        g_main_context_pop_thread_default(glib_context_);
        throw std::runtime_error(std::string("invalid bind_address: ") + kBindAddress);
    }

    g_autoptr(GSocketAddress) socket_address =
        g_inet_socket_address_new(inet_address, static_cast<guint16>(kHttpPort));
    if (!soup_server_listen(
            soup_server_,
            socket_address,
            static_cast<SoupServerListenOptions>(0),
            &error)) {
        g_main_context_pop_thread_default(glib_context_);
        const char* message = error ? error->message : "unknown error";
        throw std::runtime_error("failed to bind gateway server: " + std::string(message));
    }
    if (error) {
        g_error_free(error);
    }
    g_main_context_pop_thread_default(glib_context_);

    glib_thread_ = std::thread([this]() {
        g_main_context_push_thread_default(glib_context_);
        g_main_loop_run(glib_loop_);
        g_main_context_pop_thread_default(glib_context_);
    });
}

void GatewayNode::stop_gateway()
{
    if (glib_loop_) {
        g_main_loop_quit(glib_loop_);
    }
    if (glib_thread_.joinable()) {
        glib_thread_.join();
    }
    if (soup_server_) {
        soup_server_disconnect(soup_server_);
        g_object_unref(soup_server_);
        soup_server_ = nullptr;
    }
    if (glib_loop_) {
        g_main_loop_unref(glib_loop_);
        glib_loop_ = nullptr;
    }
    if (glib_context_) {
        g_main_context_unref(glib_context_);
        glib_context_ = nullptr;
    }
}

void GatewayNode::register_http_handlers()
{
    soup_server_add_handler(
        soup_server_,
        "/",
        [](SoupServer*, SoupServerMessage* msg, const char*, GHashTable*, gpointer user_data) {
            static_cast<GatewayNode*>(user_data)->handle_root_request(msg);
        },
        this,
        nullptr);

    soup_server_add_handler(
        soup_server_,
        "/streams",
        [](SoupServer*, SoupServerMessage* msg, const char*, GHashTable*, gpointer user_data) {
            static_cast<GatewayNode*>(user_data)->handle_streams_request(msg);
        },
        this,
        nullptr);

    soup_server_add_handler(
        soup_server_,
        "/health",
        [](SoupServer*, SoupServerMessage* msg, const char*, GHashTable*, gpointer user_data) {
            static_cast<GatewayNode*>(user_data)->handle_health_request(msg);
        },
        this,
        nullptr);

    soup_server_add_websocket_handler(
        soup_server_,
        "/ws",
        nullptr,
        nullptr,
        [](SoupServer*, SoupServerMessage* msg, const char*, SoupWebsocketConnection* connection, gpointer user_data) {
            static_cast<GatewayNode*>(user_data)->handle_websocket(msg, connection);
        },
        this,
        nullptr);
}

void GatewayNode::handle_root_request(SoupServerMessage* msg)
{
    if (std::strcmp(soup_server_message_get_method(msg), SOUP_METHOD_GET) != 0) {
        utility::set_response(msg, kHttpMethodNotAllowed, "text/plain", "Method not allowed");
        return;
    }
    utility::set_response(msg, kHttpOk, "text/plain; charset=utf-8", "gateway_node is running");
}

void GatewayNode::handle_streams_request(SoupServerMessage* msg)
{
    if (std::strcmp(soup_server_message_get_method(msg), SOUP_METHOD_GET) != 0) {
        utility::set_response(msg, kHttpMethodNotAllowed, "application/json", R"({"error":"method_not_allowed"})");
        return;
    }

    std::string body;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<utility::StreamDescriptor> streams;
        for (const auto& stream : current_streams_locked()) {
            streams.push_back({stream.id, stream.topic});
        }
        body = utility::build_streams_json(streams);
    }
    utility::set_response(msg, kHttpOk, "application/json", body);
}

void GatewayNode::handle_health_request(SoupServerMessage* msg)
{
    utility::set_response(msg, kHttpOk, "application/json", R"({"status":"ok"})");
}

void GatewayNode::handle_websocket(SoupServerMessage* msg, SoupWebsocketConnection* connection)
{
    (void)msg;
    soup_websocket_connection_send_text(connection, R"({"type":"error","message":"local websocket signaling disabled; use platform signaling server"})");
    soup_websocket_connection_close(connection, SOUP_WEBSOCKET_CLOSE_POLICY_VIOLATION, "external signaling required");
}
