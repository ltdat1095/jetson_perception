cmake_minimum_required(VERSION 3.10)
project(debug_node)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake/perception_interfacesConfig.cmake")
  set(perception_interfaces_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../install/perception_interfaces/share/perception_interfaces/cmake" CACHE PATH "Path to perception_interfaces config" FORCE)
endif()

find_package(perception_interfaces REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OPENCV REQUIRED opencv4)

if(DEFINED ENV{SDKTARGETSYSROOT})
  set(DS_INCLUDE_DIR "$ENV{SDKTARGETSYSROOT}/opt/nvidia/deepstream/deepstream-7.1/sources/includes")
else()
  set(DS_INCLUDE_DIR "/opt/nvidia/deepstream/deepstream-7.1/sources/includes")
endif()

add_executable(debug_node
  src/main.cpp
  src/DebugNode.cpp
  src/ipc/FdReceiver.cpp
)

target_include_directories(debug_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${OPENCV_INCLUDE_DIRS}
  ${DS_INCLUDE_DIR}
)

target_link_libraries(debug_node
  opencv_core
  opencv_imgproc
  nvbufsurface
  nvbufsurftransform
)

ament_target_dependencies(debug_node
  rclcpp
  sensor_msgs
  std_msgs
  builtin_interfaces
  perception_interfaces
)

install(TARGETS debug_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
