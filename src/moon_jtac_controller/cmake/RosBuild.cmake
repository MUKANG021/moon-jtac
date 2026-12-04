include("${moon_source}/cmake/SourceLists.cmake")

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic -Wconversion)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  angles
  control_msgs
  controller_interface
  generate_parameter_library
  geometry_msgs
  hardware_interface
  kinematics_interface
  lifecycle_msgs
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_kdl
  tf2_ros
  TinyXML2
  trajectory_msgs
)

# 默认保留旧串联控制器，作为统一包内的可选兼容目标。关闭后 JTAC 仍必须
# 可构建运行；共享的 ROS/KDL 适配和参数生成不属于该条件。

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# 记录构建时代码版本；配置记录日志中的 code_version 必须可追溯到构建产物，
# 不能在运行期读取工作区（那时源码可能已经被修改）。
set(MOON_JTAC_CODE_VERSION "unknown")
find_package(Git QUIET)
if(Git_FOUND)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --short=12 HEAD
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    OUTPUT_VARIABLE MOON_JTAC_GIT_COMMIT
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} rev-parse --abbrev-ref HEAD
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    OUTPUT_VARIABLE MOON_JTAC_GIT_BRANCH
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  execute_process(
    COMMAND ${GIT_EXECUTABLE} status --porcelain --untracked-files=no -- .
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    OUTPUT_VARIABLE MOON_JTAC_GIT_STATUS
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(MOON_JTAC_GIT_COMMIT)
    set(MOON_JTAC_CODE_VERSION "${MOON_JTAC_GIT_COMMIT}")
    if(MOON_JTAC_GIT_BRANCH)
      string(APPEND MOON_JTAC_CODE_VERSION "[-${MOON_JTAC_GIT_BRANCH}]")
    endif()
    if(MOON_JTAC_GIT_STATUS)
      string(APPEND MOON_JTAC_CODE_VERSION "+dirty")
    endif()
  endif()
endif()
message(STATUS "moon_jtac_controller code version: ${MOON_JTAC_CODE_VERSION}")

generate_parameter_library(moon_jtac_controller_parameters
  config/moon_jtac_controller_parameters.yaml
)

# 旧串联模式与 JTAC 导纳输入共用的参数生成库。YAML 顶层键保持
# admittance_controller，因此参数前缀和 C++ namespace 不变；生成头位于
# moon_jtac_controller/，旧 include 路径由转发头保留。
generate_parameter_library(jtac_legacy_admittance_parameters
  config/jtac_legacy_admittance_parameters.yaml
)

# 纯导纳数值核心：只依赖 Eigen，供纯测试、JTAC 和 legacy 目标共用。
add_library(moon_jtac_admittance STATIC
  ${JTAC_ADMITTANCE_SOURCES}
)
target_compile_features(moon_jtac_admittance PUBLIC cxx_std_17)
set_target_properties(moon_jtac_admittance PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(moon_jtac_admittance PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_admittance PUBLIC Eigen3::Eigen)

# 纯执行/停止模块：状态机、命令历史、制动、运动学契约与导纳运行时。
add_library(moon_jtac_execution STATIC
  ${JTAC_EXECUTION_SOURCES}
)
target_compile_features(moon_jtac_execution PUBLIC cxx_std_17)
set_target_properties(moon_jtac_execution PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(moon_jtac_execution PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_execution PUBLIC
  moon_jtac_admittance
  Eigen3::Eigen
)

# ROS/KDL 适配器：AdmittanceRule 与 JTAC 的导纳输入共享，不能只在可选
# legacy 目标中存在。仅该源文件依赖 ROS/KDL；纯头仍保持 ROS-free。
add_library(moon_jtac_admittance_ros STATIC
  src/ros/ros_kdl_kinematics_model.cpp
)
target_compile_features(moon_jtac_admittance_ros PUBLIC cxx_std_17)
set_target_properties(moon_jtac_admittance_ros PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(moon_jtac_admittance_ros PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_admittance_ros PUBLIC
  moon_jtac_admittance
  moon_jtac_execution
  Eigen3::Eigen
)
ament_target_dependencies(moon_jtac_admittance_ros PUBLIC
  kinematics_interface pluginlib rclcpp)

# 无 ROS 的轨迹子模块：校验、容差快照和采样只依赖标准库与纯执行故障类型。
# 纯测试只链接本目标，不链接 joint_trajectory_controller 或 ROS 消息。
add_library(moon_jtac_trajectory STATIC
  ${JTAC_TRAJECTORY_SOURCES}
)
target_compile_features(moon_jtac_trajectory PUBLIC cxx_std_17)
set_target_properties(moon_jtac_trajectory PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(moon_jtac_trajectory PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_trajectory PUBLIC
  moon_jtac_execution
  Eigen3::Eigen
)

# 无 ROS 的核心值/账本/诊断实现：供纯测试独立链接，不经过控制器共享库。
add_library(moon_jtac_core_types STATIC
  ${JTAC_CORE_TYPES_SOURCES}
)
target_compile_features(moon_jtac_core_types PUBLIC cxx_std_17)
set_target_properties(moon_jtac_core_types PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(moon_jtac_core_types PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_core_types PUBLIC
  moon_jtac_execution
  Eigen3::Eigen
)

# 无 ROS 的 JtacCore：生命周期、输入管理、预分配运行状态。
# 依赖轨迹子模块与核心类型/账本，但不链接任何 ROS 目标。
add_library(moon_jtac_core STATIC
  ${JTAC_CORE_SOURCES}
  ${JTAC_RUNTIME_ADAPTER_SOURCES}
)
target_compile_features(moon_jtac_core PUBLIC cxx_std_17)
set_target_properties(moon_jtac_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(moon_jtac_core PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_core PUBLIC
  moon_jtac_trajectory
  moon_jtac_core_types
  Eigen3::Eigen
)

add_library(moon_jtac_controller SHARED
  src/ros/moon_jtac_controller.cpp
  src/ros/admittance_input.cpp
  src/ros/configuration_adapter_ros.cpp
  src/ros/external_transform_buffer.cpp
  src/ros/ros_conversions.cpp
  src/ros/result_mapping.cpp
)
target_compile_features(moon_jtac_controller PUBLIC cxx_std_17)
target_compile_definitions(moon_jtac_controller PRIVATE
  MOON_JTAC_CODE_VERSION="${MOON_JTAC_CODE_VERSION}")
target_include_directories(moon_jtac_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/moon_jtac_controller>
)
target_link_libraries(moon_jtac_controller PUBLIC
  moon_jtac_controller_parameters
  moon_jtac_trajectory
  moon_jtac_core_types
  moon_jtac_core
  moon_jtac_execution
  moon_jtac_admittance_ros
  jtac_legacy_admittance_parameters
)
ament_target_dependencies(moon_jtac_controller PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

pluginlib_export_plugin_description_file(
  controller_interface moon_jtac_controller.xml)

# 可选 legacy 兼容插件。关闭后 JTAC 目标、共享参数生成库和 ROS/KDL 适配器
# 仍保留；只有旧串联控制器库、其 XML 和旧模式测试消失。
if(JTAC_BUILD_LEGACY_PLUGIN)
  add_library(jtac_legacy_admittance_ros SHARED
    src/ros/legacy/admittance_controller.cpp
  )
  target_compile_features(jtac_legacy_admittance_ros PUBLIC cxx_std_17)
  target_include_directories(jtac_legacy_admittance_ros PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/moon_jtac_controller>
  )
  target_link_libraries(jtac_legacy_admittance_ros PUBLIC
    moon_jtac_admittance
    moon_jtac_execution
    moon_jtac_admittance_ros
    jtac_legacy_admittance_parameters
    Eigen3::Eigen
  )
  ament_target_dependencies(jtac_legacy_admittance_ros PUBLIC
    ${THIS_PACKAGE_INCLUDE_DEPENDS})
  target_compile_definitions(jtac_legacy_admittance_ros PRIVATE
    "ADMITTANCE_CONTROLLER_BUILDING_DLL")
  pluginlib_export_plugin_description_file(
    controller_interface jtac_legacy_admittance.xml)
endif()

include("${moon_source}/cmake/RosTests.cmake")

install(
  DIRECTORY include/
  DESTINATION include/moon_jtac_controller
)
set(MOON_JTAC_EXPORT_TARGETS
  moon_jtac_controller
  moon_jtac_trajectory
  moon_jtac_core_types
  moon_jtac_core
  moon_jtac_admittance
  moon_jtac_execution
  moon_jtac_admittance_ros
  moon_jtac_controller_parameters
  jtac_legacy_admittance_parameters
)
if(JTAC_BUILD_LEGACY_PLUGIN)
  list(APPEND MOON_JTAC_EXPORT_TARGETS jtac_legacy_admittance_ros)
endif()
install(TARGETS ${MOON_JTAC_EXPORT_TARGETS}
  EXPORT export_moon_jtac_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

ament_export_targets(export_moon_jtac_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS} Eigen3)
ament_package()
