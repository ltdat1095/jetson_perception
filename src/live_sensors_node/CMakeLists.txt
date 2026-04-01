cmake_minimum_required(VERSION 3.10)
project(live_sensors_node)

# --------------------------------------------------
# Default C++20 for ROS
# --------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --------------------------------------------------
# Required packages
# --------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)

# Try to find perception_interfaces in the workspace install directory
# Try to find perception_interfaces in the workspace install directory
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake/perception_interfacesConfig.cmake")
  set(perception_interfaces_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake" CACHE PATH "Path to perception_interfaces config" FORCE)
endif()

find_package(perception_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED gstreamer-1.0 gstreamer-app-1.0)

# --------------------------------------------------
# Build node
# --------------------------------------------------
add_executable(live_sensors_node
  src/main.cpp
  src/sensor_list/SensorList.cpp
  src/utility/Utility.cpp
  src/ros2/ROS2Node.cpp
  src/ipc/FdPublisher.cpp
  src/image/ImageManager.cpp
  src/image/ImageCapture.cpp
)

# --------------------------------------------------
# Link libs
# --------------------------------------------------
# target_include_directories(live_sensors_node PUBLIC
#   ${FOXGLOVE_DIR}/include
#   ${CMAKE_CURRENT_SOURCE_DIR}/include
#   ${CMAKE_CURRENT_SOURCE_DIR}/include/client
#   ${CMAKE_CURRENT_SOURCE_DIR}/include/helper
#   ${CMAKE_CURRENT_SOURCE_DIR}/include/util
#   ${CMAKE_CURRENT_SOURCE_DIR}/include/foxglove
#   ${CMAKE_CURRENT_SOURCE_DIR}/include/bridge
#   ${CMAKE_CURRENT_SOURCE_DIR}/lib/websocketpp
#   ${CMAKE_CURRENT_SOURCE_DIR}/lib/nlohmann
#   ${CMAKE_CURRENT_SOURCE_DIR}/lib/foxglove/include
#   ${CMAKE_CURRENT_SOURCE_DIR}/lib/asio/asio/include
#   $<INSTALL_INTERFACE:include>
# )

if(DEFINED ENV{SDKTARGETSYSROOT})
  set(DS_INCLUDE_DIR "$ENV{SDKTARGETSYSROOT}/opt/nvidia/deepstream/deepstream-7.1/sources/includes")
  set(CUDA_INCLUDE_DIR "$ENV{SDKTARGETSYSROOT}/usr/local/cuda-12.6/include")
else()
  # Default fallback paths on target
  set(DS_INCLUDE_DIR "/opt/nvidia/deepstream/deepstream/sources/includes")
  set(CUDA_INCLUDE_DIR "/usr/local/cuda/include")
endif()

target_include_directories(live_sensors_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${GST_INCLUDE_DIRS}
  ${DS_INCLUDE_DIR}
  ${CUDA_INCLUDE_DIR}
)
target_link_libraries(live_sensors_node
  Threads::Threads
  dl
  ${GST_LIBRARIES}
  nvbufsurface
  nvbufsurftransform
)

# --------------------------------------------------
# ROS 2 dependencies
# --------------------------------------------------
ament_target_dependencies(live_sensors_node
  rclcpp
  perception_interfaces
  std_msgs
  sensor_msgs
  builtin_interfaces
)

# --------------------------------------------------
# Ament package
# --------------------------------------------------
# --------------------------------------------------
# Install
# --------------------------------------------------
install(TARGETS live_sensors_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
