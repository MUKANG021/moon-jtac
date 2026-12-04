cmake_minimum_required(VERSION 3.16)

# colcon selects the ROS build by default. The same package is also a complete
# ordinary CMake project; ROS=OFF branches before every ROS dependency lookup.
option(JTAC_BUILD_ROS "Build the ROS controller wrappers" ON)
option(JTAC_BUILD_LEGACY_PLUGIN
  "Build the legacy serial admittance controller compatibility target"
  ${JTAC_BUILD_ROS})
set(moon_source "${CMAKE_CURRENT_SOURCE_DIR}")

if(JTAC_BUILD_ROS)
  project(moon_jtac_controller LANGUAGES CXX)
  include("${moon_source}/cmake/RosBuild.cmake")
else()
  if(JTAC_BUILD_LEGACY_PLUGIN)
    message(FATAL_ERROR "JTAC_BUILD_LEGACY_PLUGIN=ON requires JTAC_BUILD_ROS=ON")
  endif()
  project(MoonJtac VERSION 1.0.0 LANGUAGES CXX)
  include("${moon_source}/cmake/PureBuild.cmake")
endif()
