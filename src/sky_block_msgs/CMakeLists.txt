# @file    CMakeLists.txt
# @author  lyh
# @date    2026-11-27
# @brief   生成 sky_block_msgs/action/Command 接口。

cmake_minimum_required(VERSION 3.8)
project(sky_block_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Command.action")

ament_export_dependencies(rosidl_default_runtime)

ament_package()
