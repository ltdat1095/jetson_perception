cmake_minimum_required(VERSION 3.10)
project(gateway_node)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake/perception_interfacesConfig.cmake")
  set(perception_interfaces_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake" CACHE PATH "Path to perception_interfaces config" FORCE)
endif()

find_package(perception_interfaces REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(GSTREAMER REQUIRED
  gstreamer-1.0
  gstreamer-app-1.0
  gstreamer-sdp-1.0
  gstreamer-webrtc-1.0
  libsoup-3.0
)
pkg_check_modules(GRPC REQUIRED grpc++)

if(DEFINED ENV{SDKTARGETSYSROOT})
  set(DS_INCLUDE_DIR "$ENV{SDKTARGETSYSROOT}/opt/nvidia/deepstream/deepstream-7.1/sources/includes")
else()
  set(DS_INCLUDE_DIR "/opt/nvidia/deepstream/deepstream-7.1/sources/includes")
endif()

add_executable(gateway_node
  src/main.cpp
  src/gateway/GatewayNode.cpp
  src/gateway/GatewayNodeHttp.cpp
  src/gateway/GatewayNodeFrames.cpp
  src/webRTC/WebRtcSession.cpp
  src/ipc/FdReceiver.cpp
  src/signaling/RobotSignalingClient.cpp
  src/utility/Utils.cpp
  src/utility/FrameOverlay.cpp
  src/utility/DmabufFrameUtils.cpp
)

target_include_directories(gateway_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/gateway
  ${CMAKE_CURRENT_SOURCE_DIR}/src/webRTC
  ${CMAKE_CURRENT_SOURCE_DIR}/src/signaling
  ${CMAKE_CURRENT_SOURCE_DIR}/src/utility
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party
  ${CMAKE_CURRENT_SOURCE_DIR}/../../lib
  ${GSTREAMER_INCLUDE_DIRS}
  ${GRPC_INCLUDE_DIRS}
  ${DS_INCLUDE_DIR}
)

target_link_libraries(gateway_node
  ${GSTREAMER_LIBRARIES}
  ${GRPC_LIBRARIES}
  nvbufsurface
  nvbufsurftransform
)

target_compile_options(gateway_node PUBLIC ${GSTREAMER_CFLAGS_OTHER} ${GRPC_CFLAGS_OTHER})
target_compile_definitions(gateway_node PUBLIC GST_USE_UNSTABLE_API)
target_link_directories(gateway_node PUBLIC ${GSTREAMER_LIBRARY_DIRS} ${GRPC_LIBRARY_DIRS})

ament_target_dependencies(gateway_node
  rclcpp
  builtin_interfaces
  perception_interfaces
)

install(TARGETS gateway_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
