cmake_minimum_required(VERSION 3.16)
project(moon_jtac_controller LANGUAGES CXX)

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
option(JTAC_BUILD_LEGACY_PLUGIN
  "Build the legacy serial admittance controller compatibility target" ON)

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
  src/moon_jtac_controller_parameters.yaml
)

# 旧串联模式与 JTAC 导纳输入共用的参数生成库。YAML 顶层键保持
# admittance_controller，因此参数前缀和 C++ namespace 不变；生成头位于
# moon_jtac_controller/，旧 include 路径由转发头保留。
generate_parameter_library(jtac_legacy_admittance_parameters
  src/jtac_legacy_admittance_parameters.yaml
)

# 纯导纳数值核心：只依赖 Eigen，供纯测试、JTAC 和 legacy 目标共用。
add_library(moon_jtac_admittance STATIC
  src/admittance_core.cpp
  src/wrench_processor.cpp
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
  src/stop_generator.cpp
  src/execution_state_machine.cpp
  src/command_history.cpp
  src/kinematics_contract.cpp
  src/admittance_runtime.cpp
  src/brake_feasibility.cpp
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
  src/legacy/ros_kdl_kinematics_model.cpp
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
  src/trajectory_validator.cpp
  src/trajectory_tolerances.cpp
  src/trajectory_sampler.cpp
  src/goal_management.cpp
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
  src/configuration_record.cpp
  src/goal_ledger.cpp
  src/parameter_snapshot.cpp
  src/feedback_snapshot.cpp
  src/jtac_configuration.cpp
  src/cycle_clock.cpp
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
  src/jtac_core.cpp
  src/admittance_runtime_adapter.cpp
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
  src/moon_jtac_controller.cpp
  src/admittance_input.cpp
  src/configuration_adapter_ros.cpp
  src/external_transform_buffer.cpp
  src/ros_conversions.cpp
  src/result_mapping.cpp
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
    src/legacy/admittance_controller.cpp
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

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(joint_trajectory_controller REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(controller_manager_msgs REQUIRED)
  find_package(kinematics_interface_kdl REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  add_definitions(-DTEST_FILES_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/test")

  # 集成测试专用硬件：一阶位置/速度跟随，速度来自真实位置差分；
  # 故障模式通过测试进程共享库注入，插件和测试必须链接同一份共享状态。
  add_library(jtac_test_hardware_state SHARED test/jtac_test_hardware_state.cpp)
  target_include_directories(jtac_test_hardware_state PUBLIC test)
  add_library(jtac_test_hardware SHARED test/jtac_sim_hardware.cpp)
  target_link_libraries(jtac_test_hardware jtac_test_hardware_state)
  ament_target_dependencies(jtac_test_hardware
    hardware_interface
    pluginlib
    rclcpp
  )
  pluginlib_export_plugin_description_file(
    hardware_interface test/jtac_sim_hardware.xml)
  install(TARGETS jtac_test_hardware jtac_test_hardware_state
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
  )

  # 真实 controller_manager + 真实 Action client/server 的最小假硬件验收：
  # 正常完成、非零速度取消后的多周期停止、故障锁存与生命周期恢复。
  add_rostest_with_parameters_gmock(test_jtac_manager_integration
    test/test_manager_integration.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_manager_integration_params.yaml
  )
  target_link_libraries(test_jtac_manager_integration jtac_test_hardware_state)
  ament_target_dependencies(test_jtac_manager_integration
    control_msgs
    controller_interface
    controller_manager
    controller_manager_msgs
    hardware_interface
    lifecycle_msgs
    rclcpp
    rclcpp_action
    std_msgs
  )
  set_tests_properties(test_jtac_manager_integration PROPERTIES TIMEOUT 180)

  # 真实导纳接线：真实 AdmittanceRuleInput + KDL + 六维力 state 接口 +
  # 外部基座变换。参数文件由测试按同一份 URDF 生成，避免模型双份拷贝。
  add_rostest_with_parameters_gmock(test_jtac_admittance_integration
    test/test_manager_integration_admittance.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_manager_integration_params.yaml
  )
  target_link_libraries(test_jtac_admittance_integration jtac_test_hardware_state)
  ament_target_dependencies(test_jtac_admittance_integration
    control_msgs
    controller_interface
    controller_manager
    controller_manager_msgs
    geometry_msgs
    hardware_interface
    rclcpp
    rclcpp_action
    std_msgs
  )
  set_tests_properties(test_jtac_admittance_integration PROPERTIES TIMEOUT 240)

  # 纯轨迹/容差/账本测试：只链接纯库，不链接 joint_trajectory_controller，
  # 不初始化 rclcpp、不创建节点、不使用 ROS 消息。
  ament_add_gmock(test_moon_jtac_trajectory_pure
    test/test_trajectory_pure.cpp
  )
  target_link_libraries(test_moon_jtac_trajectory_pure
    moon_jtac_trajectory
    moon_jtac_core_types)

  # 纯配置/时钟测试：不初始化 ROS，不读取参数服务器。
  ament_add_gmock(test_moon_jtac_configuration_pure
    test/test_configuration_pure.cpp
  )
  target_link_libraries(test_moon_jtac_configuration_pure
    moon_jtac_core_types)

  # 纯目标管理：接收仲裁、准备、取消匹配、结果领取/确认。
  ament_add_gmock(test_moon_jtac_goal_pure
    test/test_goal_management_pure.cpp
  )
  target_link_libraries(test_moon_jtac_goal_pure
    moon_jtac_trajectory
    moon_jtac_core_types)

  # 纯核心：生命周期、激活/停用、输入管理与实例隔离。不初始化 ROS。
  ament_add_gmock(test_moon_jtac_core_pure
    test/test_jtac_core_pure.cpp
  )
  target_link_libraries(test_moon_jtac_core_pure
    moon_jtac_core)

  # 纯导纳运行接入：适配器调用同一 AdmittanceRuntime，运动学由测试宿主提供。
  ament_add_gmock(test_moon_jtac_admittance_runtime_adapter
    test/test_admittance_runtime_adapter.cpp
  )
  target_link_libraries(test_moon_jtac_admittance_runtime_adapter
    moon_jtac_core)

  # ROS 配置适配层：生成参数对象到纯输入的映射。
  ament_add_gmock(test_moon_jtac_configuration_adapter
    test/test_configuration_adapter.cpp
  )
  target_link_libraries(test_moon_jtac_configuration_adapter
    moon_jtac_controller)

  # ROS 侧对照：保留 JTC 插值参考、结果映射、外部变换缓冲，
  # 并验证 ROS Goal → 纯请求的转换不改变验证/容差结果。
  ament_add_gmock(test_moon_jtac_trajectory_ros
    test/test_trajectory_ros.cpp
  )
  target_link_libraries(test_moon_jtac_trajectory_ros
    moon_jtac_controller
    joint_trajectory_controller::joint_trajectory_controller)
  ament_target_dependencies(test_moon_jtac_trajectory_ros
    control_msgs
    rclcpp
    trajectory_msgs
  )

  # ROS → 纯类型转换：字段保留、时间编码边界、容差原始值，
  # 以及旧 ROS 校验结果与纯请求往返后的结果一致性。
  ament_add_gmock(test_ros_conversions
    test/test_ros_conversions.cpp
  )
  target_link_libraries(test_ros_conversions moon_jtac_controller)
  ament_target_dependencies(test_ros_conversions
    control_msgs
    trajectory_msgs
  )

  # 插件加载、配置、激活与无目标保持。
  ament_add_gmock(test_moon_jtac_controller
    test/test_moon_jtac_controller.cpp
  )
  target_link_libraries(test_moon_jtac_controller moon_jtac_controller)
  ament_target_dependencies(test_moon_jtac_controller
    controller_interface
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
  )
  # 测试重载全局 operator new/delete 统计实时周期分配；GCC 会把 malloc/free
  # 误报为 new/delete 不匹配。
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(test_moon_jtac_controller PRIVATE -Wno-mismatched-new-delete)
  endif()

  # ---------- 迁移过来的纯导纳/执行测试 ----------
  ament_add_gmock(test_admittance_core
    test/test_admittance_core.cpp)
  target_link_libraries(test_admittance_core
    moon_jtac_admittance
    Eigen3::Eigen)

  ament_add_gmock(test_admittance_equivalence
    test/test_admittance_equivalence.cpp)
  target_link_libraries(test_admittance_equivalence
    moon_jtac_admittance
    Eigen3::Eigen)

  ament_add_gmock(test_admittance_runtime
    test/test_admittance_runtime.cpp)
  target_link_libraries(test_admittance_runtime
    moon_jtac_execution
    Eigen3::Eigen)

  ament_add_gmock(test_stop_generator
    test/test_stop_generator.cpp)
  target_link_libraries(test_stop_generator moon_jtac_execution)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(test_stop_generator PRIVATE -Wno-mismatched-new-delete)
  endif()

  ament_add_gmock(test_execution_state_machine
    test/test_execution_state_machine.cpp)
  target_link_libraries(test_execution_state_machine moon_jtac_execution)

  ament_add_gmock(test_execution_common
    test/test_execution_common.cpp)
  target_link_libraries(test_execution_common moon_jtac_execution)

  # 共享 ROS/KDL 适配器测试：不依赖可选 legacy 插件库。
  ament_add_gmock(test_kinematics_adapter
    test/test_kinematics_adapter.cpp)
  target_link_libraries(test_kinematics_adapter
    moon_jtac_admittance_ros
    Eigen3::Eigen)
  ament_target_dependencies(test_kinematics_adapter rclcpp)

  ament_add_gmock(test_kinematics_contract
    test/test_kinematics_contract.cpp)
  target_link_libraries(test_kinematics_contract
    moon_jtac_admittance_ros
    moon_jtac_execution
    Eigen3::Eigen)
  ament_target_dependencies(test_kinematics_contract rclcpp)

  ament_add_gmock(test_admittance_runtime_ros
    test/test_admittance_runtime_ros.cpp)
  target_link_libraries(test_admittance_runtime_ros
    moon_jtac_admittance_ros
    moon_jtac_execution
    Eigen3::Eigen)
  ament_target_dependencies(test_admittance_runtime_ros rclcpp)

  # ---------- 可选 legacy 串联控制器测试 ----------
  if(JTAC_BUILD_LEGACY_PLUGIN)
    add_rostest_with_parameters_gmock(test_load_admittance_controller
      test/test_load_admittance_controller.cpp
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_params.yaml
    )
    ament_target_dependencies(test_load_admittance_controller
      controller_manager
      hardware_interface
      ros2_control_test_assets
    )

    # 集成测试用标准 FTS 接口名插件（semantic_components 期望 force.x/torque.x）。
    add_library(test_standard_fts_sensor SHARED test/test_standard_fts_sensor.cpp)
    ament_target_dependencies(test_standard_fts_sensor hardware_interface pluginlib)
    pluginlib_export_plugin_description_file(
      hardware_interface test/test_standard_fts_sensor.xml)
    install(
      TARGETS test_standard_fts_sensor
      LIBRARY DESTINATION lib
      ARCHIVE DESTINATION lib
      RUNTIME DESTINATION bin
    )

    add_rostest_with_parameters_gmock(
      test_legacy_admittance_manager_integration
      test/test_legacy_admittance_manager_integration.cpp
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_legacy_admittance_manager_integration_params.yaml
    )
    ament_target_dependencies(test_legacy_admittance_manager_integration
      controller_manager
      controller_manager_msgs
      control_msgs
      hardware_interface
      rclcpp
      ros2_control_test_assets
      std_msgs
      std_srvs
      trajectory_msgs
    )
    set_tests_properties(
      test_legacy_admittance_manager_integration PROPERTIES TIMEOUT 120)

    add_rostest_with_parameters_gmock(test_admittance_controller
      test/test_admittance_controller.cpp
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_params.yaml
    )
    target_link_libraries(test_admittance_controller jtac_legacy_admittance_ros)
    ament_target_dependencies(test_admittance_controller
      control_msgs
      controller_interface
      hardware_interface
      ros2_control_test_assets
    )
    set_tests_properties(test_admittance_controller PROPERTIES TIMEOUT 180)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
      target_compile_options(
        test_admittance_controller PRIVATE -Wno-mismatched-new-delete)
    endif()
  endif()
endif()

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
