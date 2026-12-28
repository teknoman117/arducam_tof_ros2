# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(arducam_tof_ros2 LANGUAGES CXX)

# The point cloud is computed on the robot's CPU for every frame: optimize unless told otherwise.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

# Arducam's SDK (arducam-tof-sdk-dev, see README.md). Optional: a workspace with this package can
# then also be built on machines that do not have the SDK.
find_package(ArducamDepthCamera QUIET)
set(sdk_problem "was not found")
set(sdk_usable FALSE)
if(TARGET ArducamDepthCamera::ArducamDepthCamera)
  # Its package does not depend on all the libraries it needs (arducam-config-parser-dev). The
  # component would link without them, and fail only when it is loaded; an executable does not link.
  include(CheckCXXSourceCompiles)
  unset(ARDUCAM_SDK_LINKS CACHE)  # check again: the missing package may be there now
  set(CMAKE_REQUIRED_LIBRARIES ArducamDepthCamera::ArducamDepthCamera)
  check_cxx_source_compiles("
    #include <ArducamTOFCamera.hpp>
    int main() {Arducam::ArducamTOFCamera camera; return camera.stop();}"
    ARDUCAM_SDK_LINKS)
  unset(CMAKE_REQUIRED_LIBRARIES)
  set(sdk_usable ${ARDUCAM_SDK_LINKS})
  set(sdk_problem "is in ${ArducamDepthCamera_DIR}, but a program with it does not link (is \
arducam-config-parser-dev installed?)")
endif()

# Everything but the camera: built and tested with or without the SDK.
add_library(tof_core STATIC
  src/projection.cpp
  src/tof_node_base.cpp
  src/video_device.cpp
)
set_target_properties(tof_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(tof_core PUBLIC cxx_std_17)
target_include_directories(tof_core PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src>)
target_link_libraries(tof_core PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  Threads::Threads
)

if(sdk_usable)
  message(STATUS "arducam_tof_ros2: Arducam SDK found in ${ArducamDepthCamera_DIR}")
  add_library(tof_node_component SHARED
    src/arducam_camera.cpp
    src/tof_node.cpp
  )
  target_link_libraries(tof_node_component PRIVATE
    tof_core
    rclcpp_components::component
    ArducamDepthCamera::ArducamDepthCamera
  )
  # Also creates the executable tof_node, and the ament index entry that launch files can look up
  # to see that the component is there.
  rclcpp_components_register_node(tof_node_component
    PLUGIN "arducam_tof_ros2::TofNode"
    EXECUTABLE tof_node
  )
  install(TARGETS tof_node_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
else()
  message(WARNING
    "Arducam's ToF SDK (ArducamDepthCamera, package arducam-tof-sdk-dev) ${sdk_problem}: "
    "arducam_tof_ros2 is built WITHOUT its node. The component arducam_tof_ros2::TofNode and "
    "the executable tof_node will not exist. See the package's README.md to install the SDK.")
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The style in .clang-format
  find_program(CLANG_FORMAT clang-format)
  if(CLANG_FORMAT)
    file(GLOB cpp_files CONFIGURE_DEPENDS src/*.?pp test/*.?pp)
    add_test(NAME clang_format COMMAND ${CLANG_FORMAT} --dry-run --Werror ${cpp_files}
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  else()
    message(STATUS "clang-format was not found: the code style is not tested")
  endif()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_projection test/test_projection.cpp)
  target_link_libraries(test_projection tof_core)

  ament_add_gtest(test_video_device test/test_video_device.cpp)
  target_link_libraries(test_video_device tof_core)

  # The node on a fake camera, with real publishers: a private ROS graph.
  ament_add_gtest(test_tof_node_base test/test_tof_node_base.cpp
    ENV ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_tof_node_base tof_core)
endif()

ament_package()
