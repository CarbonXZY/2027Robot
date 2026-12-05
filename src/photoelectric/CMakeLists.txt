cmake_minimum_required(VERSION 3.8)
project(photoelectric)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(shared_package REQUIRED)

# 光电开关插件：hardware 传感器 + broadcaster 控制器，编译成一个库
add_library(photoelectric_hardware SHARED src/photoelectric_system.cpp)
target_compile_features(photoelectric_hardware PUBLIC cxx_std_17)
target_include_directories(photoelectric_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(photoelectric_hardware
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  controller_interface
  pluginlib
  std_msgs
  shared_package)

# 同一个 xml 给两类基类各注册一条
pluginlib_export_plugin_description_file(hardware_interface photoelectric_plugin.xml)
pluginlib_export_plugin_description_file(controller_interface photoelectric_plugin.xml)

install(TARGETS photoelectric_hardware
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle hardware_interface controller_interface pluginlib std_msgs shared_package)

ament_package()
