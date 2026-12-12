# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.8)
project(eds_ros2_diagnostics_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(diagnostic_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ReadDid.srv"
  DEPENDENCIES diagnostic_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
