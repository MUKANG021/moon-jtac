cmake_minimum_required(VERSION 3.16)
project(plugin_origin_probe LANGUAGES CXX)

# 独立验收探针，不注册为 ROS 包；从当前已 source 的 ROS/工作区环境解析
# 导出的 CMake 目标。
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(plugin_origin_probe plugin_origin_probe.cpp)
target_compile_features(plugin_origin_probe PRIVATE cxx_std_17)
target_link_libraries(plugin_origin_probe
  controller_interface::controller_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  ${CMAKE_DL_LIBS})
