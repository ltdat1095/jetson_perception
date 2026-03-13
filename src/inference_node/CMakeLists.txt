cmake_minimum_required(VERSION 3.10)
project(inference_node)

# --------------------------------------------------
# Default C++20 for ROS
# --------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --------------------------------------------------
# Required packages
# --------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rmw_implementation REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)

# Try to find perception_interfaces in the workspace install directory
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake/perception_interfacesConfig.cmake")
  set(perception_interfaces_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake" CACHE PATH "Path to perception_interfaces config" FORCE)
endif()

find_package(perception_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED gstreamer-1.0 gstreamer-app-1.0 gstreamer-rtsp-server-1.0 gstreamer-allocators-1.0 gstreamer-video-1.0)

# --------------------------------------------------
# Build node
# --------------------------------------------------
add_executable(inference_node
  src/main.cpp
  src/InferenceManager.cpp
  src/ipc/FdReceiver.cpp
  src/ros2/ROS2Node.cpp
)

# GCC 13 can emit false-positive -Wstringop-overflow warnings from
# rclcpp intra-process publish templates; suppress for this target only.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(inference_node PRIVATE -Wno-stringop-overflow)
endif()

# --------------------------------------------------
# Include directories
# --------------------------------------------------
if(DEFINED ENV{SDKTARGETSYSROOT})
  set(DS_INCLUDE_DIR "$ENV{SDKTARGETSYSROOT}/opt/nvidia/deepstream/deepstream-7.1/sources/includes")
  set(CUDA_INCLUDE_DIR "$ENV{SDKTARGETSYSROOT}/usr/local/cuda-12.6/include")
else()
  # Default fallback paths on target
  set(DS_INCLUDE_DIR "/opt/nvidia/deepstream/deepstream/sources/includes")
  set(CUDA_INCLUDE_DIR "/usr/local/cuda/include")
endif()

target_include_directories(inference_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${GST_INCLUDE_DIRS}
  ${DS_INCLUDE_DIR}
  ${CUDA_INCLUDE_DIR}
)

# --------------------------------------------------
# Link libraries
# --------------------------------------------------
target_link_libraries(inference_node
  Threads::Threads
  dl
  ${GST_LIBRARIES}
  nvbufsurface
  nvbufsurftransform
)

# DeepStream libraries - use full path for cross-compilation
set(DS_LIB_DIR "$ENV{SDKTARGETSYSROOT}/opt/nvidia/deepstream/deepstream-7.1/lib")
if(NOT EXISTS "$ENV{SDKTARGETSYSROOT}")
  set(DS_LIB_DIR "/opt/nvidia/deepstream/deepstream-7.1/lib")
endif()

target_link_libraries(inference_node
  nvinfer
  ${DS_LIB_DIR}/libnvdsgst_meta.so
)

# --------------------------------------------------
# ROS 2 dependencies
# --------------------------------------------------
ament_target_dependencies(inference_node
  ament_index_cpp
  rclcpp
  rmw
  rmw_implementation
  perception_interfaces
  std_msgs
  sensor_msgs
  builtin_interfaces
)

# --------------------------------------------------
# Install
# --------------------------------------------------
install(TARGETS inference_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install config files
install(FILES config/config.txt
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
