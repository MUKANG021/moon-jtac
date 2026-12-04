cmake_minimum_required(VERSION 3.16)
project(MoonJtac VERSION 1.0.0 LANGUAGES CXX)

# Compatibility entry. All sources, examples and install rules belong to the
# unified package. New consumers can configure that package with ROS=OFF.
option(JTAC_BUILD_ROS "Build ROS wrappers (use the unified package entry)" OFF)
option(JTAC_BUILD_LEGACY_PLUGIN "Build the legacy ROS plugin" OFF)
if(JTAC_BUILD_ROS OR JTAC_BUILD_LEGACY_PLUGIN)
  message(FATAL_ERROR
    "Use src/moon_jtac_controller with JTAC_BUILD_ROS=ON for ROS wrappers")
endif()
set(moon_source "${CMAKE_CURRENT_SOURCE_DIR}/../src/moon_jtac_controller")
include("${moon_source}/cmake/PureBuild.cmake")
