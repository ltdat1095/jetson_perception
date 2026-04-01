# gateway_node

`gateway_node` is the ROS 2 package that exposes camera streams from Jetson Perception to remote clients over WebRTC.

It does three jobs:

1. Discovers available camera topics from `/sensor_list`.
2. Receives GPU-backed frames for each camera over a local Unix socket bridge.
3. Negotiates WebRTC sessions through an external signaling server, then streams video to the client.

## High-level flow

Runtime flow:

1. `main.cpp` starts ROS 2 and spins `GatewayNode`.
2. `GatewayNode` subscribes to `/sensor_list`.
3. For each sensor, it creates a `TopicState`:
   - subscribes to `<camera_topic>_inference`
   - starts an `ipc::FdReceiver` for frames
   - registers a stable `stream_id`
4. The node starts:
   - an HTTP server on `0.0.0.0:8080`
   - a long-lived gRPC bidi stream to the signaling server
5. A remote client sends signaling messages through the platform signaling server.
6. On `offer`, the node creates a `WebRtcSession`, sends `session_ready`, applies the remote SDP, creates an answer, and sends the answer back through signaling.
7. Incoming frames are converted to RGB with optional inference overlay and pushed into the session’s GStreamer WebRTC pipeline.

## Network interfaces

The node exposes:

- `GET /`
  - returns plain text: `gateway_node is running`
- `GET /streams`
  - returns available camera streams as JSON
- `GET /health`
  - returns `{"status":"ok"}`
- `GET /ws`
  - intentionally disabled for real signaling
  - always returns a websocket error telling the client to use the platform signaling server

Important detail: local websocket signaling is not used in the current implementation. The active signaling path is the external gRPC signaling server.

## Authentication

There are two separate concepts here: robot identity and client authentication.

### Robot identity

The gateway identifies itself to the signaling layer by sending `robot_id` on the gRPC stream.

Current behavior:

- `signaling_server` comes from the config file
- `robot_id` comes from the config file
- the client uses `grpc::InsecureChannelCredentials()`
- on connect, it sends a registration message with:
  - empty `type`
  - empty `session_id`
  - populated `robot_id`
  - empty `payload`

That means the signaling server identifies the robot by the provided `robot_id`, but there is no TLS, token, API key, or signed credential in this package.

### Client authentication

There is no browser/client authentication implemented inside `gateway_node`.

Specifically:

- `/streams` is publicly readable to anything that can reach port `8080`
- `/health` is publicly readable
- `/` is publicly readable
- `/ws` is disabled rather than protected
- signaling messages arriving from the external signaling service are trusted

So if you need real auth, it must be added outside this node or inside the signaling server, for example:

- mutual TLS between robot and signaling server
- bearer token or signed robot credential on registration
- authenticated users on the platform side before they are allowed to create signaling sessions
- authorization rules mapping users to allowed `robot_id`s

## Signaling protocol

The signaling transport uses a custom protobuf-like wire message over a gRPC bidirectional stream.

Message fields:

- `type`
- `session_id`
- `robot_id`
- `payload`

The gateway handles these incoming message types:

- `offer`
  - payload JSON must contain `sdp`
- `ice_candidate`
  - payload JSON must contain `candidate` and `sdpMLineIndex`
- `session_close`
  - closes and removes the session

The gateway sends these outgoing message types:

- registration message on initial connect
- `session_ready`
  - payload contains `streamId`, `cameraTopic`, `width`, `height`
- `answer`
  - payload contains SDP answer JSON
- `ice_candidate`
  - payload contains ICE candidate JSON

Important behavior:

- the node does not require the client to name a stream in the signaling payload
- if no session exists yet, it picks the first available ready camera topic
- a session can only be created when that topic has a known frame width and height

## How video gets into the gateway

Frames do not arrive through ROS image messages.

Instead, each camera topic gets an `ipc::FdReceiver` that connects to:

- `/tmp/jetson_perception_fd_<sanitized_topic>.sock`

Each socket packet contains:

- frame width and height
- stride
- pixel format
- data size
- sequence number
- timestamp
- `NvBufSurfaceMapParams`
- one transferred file descriptor for the DMA buffer

This is a zero-copy oriented local bridge from the Jetson capture/inference side into the gateway.

## Inference handling

For every discovered camera topic, the node also subscribes to:

- `<camera_topic>_inference`

Latest inference is cached per topic. When a frame is processed, detection boxes are drawn directly into the RGB frame before the frame is pushed to WebRTC.

Current limitation:

- `WebRtcSession::send_metadata()` is a stub
- metadata is not actively delivered to the remote client

## WebRTC pipeline

Each client session owns one `WebRtcSession` with a GStreamer pipeline roughly equivalent to:

`appsrc -> videoconvert -> I420 -> vp8enc -> rtpvp8pay -> webrtcbin`

Notable details:

- video is encoded as VP8
- frame pacing is fixed to `30 fps`
- `webrtcbin` is configured as send-only
- `stun_server` comes from the config file
- the gateway reads the client offer SDP and updates the negotiated VP8 payload type before creating the answer

## Code structure

### Package layout

- `src/main.cpp`
  - ROS 2 entrypoint
- `src/gateway/GatewayNode.hpp`
  - node state, topic/session maps, and method declarations
- `src/gateway/GatewayNode.cpp`
  - main node orchestration, ROS subscriptions, session management, signaling dispatch
- `src/gateway/GatewayNodeHttp.cpp`
  - libsoup server setup and HTTP route handlers
- `src/gateway/GatewayNodeFrames.cpp`
  - frame ingestion and session frame fan-out
- `src/signaling/RobotSignalingClient.hpp`
  - signaling client interface
- `src/signaling/RobotSignalingClient.cpp`
  - gRPC connection loop and reconnect behavior
- `src/webRTC/WebRtcSession.hpp`
  - per-session WebRTC pipeline interface
- `src/webRTC/WebRtcSession.cpp`
  - GStreamer pipeline creation, SDP answer generation, ICE handling
- `src/ipc/FdReceiver.hpp`
  - FD bridge packet definition and receiver interface
- `src/ipc/FdReceiver.cpp`
  - Unix domain socket receive loop and FD extraction
- `src/utility/Utils.hpp`
  - shared JSON, HTTP, topic, and signaling wire helpers
- `src/utility/Utils.cpp`
  - implementation of shared helpers
- `src/utility/FrameOverlay.hpp`
  - frame overlay interface
- `src/utility/FrameOverlay.cpp`
  - detection box drawing helpers
- `src/utility/DmabufFrameUtils.hpp`
  - DMA-BUF import helper interface
- `src/utility/DmabufFrameUtils.cpp`
  - DMA-BUF to RGB conversion
- `tools/gateway_test_client/`
  - standalone browser test client for local development

### Main class responsibilities

`GatewayNode`

- owns HTTP server and GLib loop
- subscribes to sensor and inference topics
- owns per-topic session state
- receives signaling messages and routes them to sessions
- creates and removes `WebRtcSession` objects

`RobotSignalingClient`

- keeps a background connection to the signaling server
- reconnects automatically on failure
- sends and receives raw signaling envelopes

`FdReceiver`

- connects to the local Unix socket for one camera topic
- receives frame metadata plus DMA buffer FD
- hands frames to `GatewayNode`

`WebRtcSession`

- owns one GStreamer pipeline per remote viewer
- accepts remote offer SDP
- creates and sends answer SDP
- forwards local ICE candidates
- accepts remote ICE candidates
- streams encoded VP8 video

## Configuration

`gateway_node` loads its startup config from the JSON file pointed to by `GATEWAY_CONFIG_PATH`.

Required fields:

- `stun_server`
- `robot_id`
- `signaling_server`

Example config file:

```json
{
  "stun_server": "stun://stun.l.google.com:19302",
  "robot_id": "jetson-orin-01",
  "signaling_server": "10.0.0.5:50051"
}
```

Example startup:

```bash
export GATEWAY_CONFIG_PATH=/path/to/gateway_config.json
ros2 run gateway_node gateway_node \
  --ros-args
```

## Build dependencies

The package depends on:

- ROS 2 `rclcpp`
- `perception_interfaces`
- GStreamer:
  - `gstreamer-1.0`
  - `gstreamer-app-1.0`
  - `gstreamer-sdp-1.0`
  - `gstreamer-webrtc-1.0`
- `libsoup-3.0`
- `grpc++`
- NVIDIA DeepStream headers and `nvbufsurface`

## Practical limitations

Current implementation limits worth knowing:

- no real auth inside the gateway
- insecure gRPC channel
- local websocket signaling path is disabled
- metadata channel is not implemented
- stream selection is weak during signaling; new sessions fall back to the first ready topic
- CORS is fully open with `Access-Control-Allow-Origin: *`

## If you want to add proper authentication

The most direct place to improve auth is `RobotSignalingClient`.

Typical changes would be:

1. switch from `InsecureChannelCredentials()` to TLS credentials
2. include an auth token or signed robot credential in initial registration metadata or message payload
3. validate session ownership on the signaling server before forwarding `offer` or `ice_candidate`
4. optionally protect `/streams` and `/health` with an HTTP auth layer if they are exposed outside a trusted network
