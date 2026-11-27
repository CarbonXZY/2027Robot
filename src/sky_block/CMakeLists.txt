# @file    CMakeLists.txt
# @author  lyh
# @date    2026-11-27
# @brief   编译天空方块硬件接口/控制器插件库 sky_block_hardware。

cmake_minimum_required(VERSION 3.8)
project(sky_block)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sky_block_msgs REQUIRED)
find_package(shared_package REQUIRED)

# ros2_control 硬件接口/控制器插件（编译成动态库，由 pluginlib 加载）
add_library(sky_block_hardware SHARED src/sky_block_system.cpp)
target_compile_features(sky_block_hardware PUBLIC cxx_std_17)
target_include_directories(sky_block_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sky_block_hardware
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  hardware_interface
  controller_interface
  pluginlib
  sky_block_msgs
  shared_package)

# 注册为 hardware_interface / controller_interface 插件（同一个 xml，两类基类各一条）
pluginlib_export_plugin_description_file(hardware_interface sky_block_plugin.xml)
pluginlib_export_plugin_description_file(controller_interface sky_block_plugin.xml)

install(TARGETS sky_block_hardware
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_action rclcpp_lifecycle hardware_interface controller_interface pluginlib sky_block_msgs shared_package)

ament_package()
