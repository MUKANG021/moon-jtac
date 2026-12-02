cmake_minimum_required(VERSION 3.16)
project(admittance_controller LANGUAGES CXX)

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
  pluginlib
  rclcpp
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

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
find_package(Eigen3 REQUIRED NO_MODULE)

generate_parameter_library(admittance_controller_parameters
  src/admittance_controller_parameters.yaml
)

# 独立数值核心库：只依赖 Eigen，不使用 ROS、参数监听器或插件。
# 作为静态库链接进共享控制器插件，因此必须启用 PIC。
add_library(admittance_core STATIC
  src/admittance_core.cpp
  src/wrench_processor.cpp
)
target_compile_features(admittance_core PUBLIC cxx_std_17)
set_target_properties(admittance_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(admittance_core PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/admittance_controller>
)
target_link_libraries(admittance_core PUBLIC Eigen3::Eigen)

# 无 ROS 依赖的停止生成器：供控制器和 test_stop_generator 共用。
add_library(admittance_stop STATIC
  src/stop_generator.cpp
)
target_compile_features(admittance_stop PUBLIC cxx_std_17)
set_target_properties(admittance_stop PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(admittance_stop PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/admittance_controller>
)

# 公共执行库：执行状态机、命令历史/最终检查、制动可行性。
# 只包含纯实现，不持有控制器实例状态；每个控制器分别持有自己的状态。
# 公共头不得包含 ROS 消息头；ROS 调用点通过 command_history_ros.hpp 适配视图。
# 导出为共享库，新旧控制器加载同一份实现。
add_library(admittance_execution SHARED
  src/execution_state_machine.cpp
  src/command_history.cpp
  src/brake_feasibility.cpp
  src/kinematics_contract.cpp
  src/admittance_runtime.cpp
)
target_compile_features(admittance_execution PUBLIC cxx_std_17)
target_include_directories(admittance_execution PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/admittance_controller>
)
target_link_libraries(admittance_execution PUBLIC
  admittance_core
  admittance_stop
  Eigen3::Eigen
)

add_library(admittance_controller SHARED
  src/admittance_controller.cpp
  src/ros_kdl_kinematics_model.cpp
)
target_compile_features(admittance_controller PUBLIC cxx_std_17)
target_include_directories(admittance_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/admittance_controller>
)
target_link_libraries(admittance_controller PUBLIC
  admittance_controller_parameters
  admittance_core
  admittance_stop
  admittance_execution
  Eigen3::Eigen
)
ament_target_dependencies(admittance_controller PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(admittance_controller PRIVATE "ADMITTANCE_CONTROLLER_BUILDING_DLL")

pluginlib_export_plugin_description_file(controller_interface admittance_controller.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  # Dynamically loaded during test
  find_package(kinematics_interface_kdl REQUIRED)

  add_definitions(-DTEST_FILES_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/test")

  # test loading admittance controller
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

  # 真实 controller_manager 集成：通过 CM update 循环验证停止跨多个周期。
  add_rostest_with_parameters_gmock(test_manager_integration
    test/test_manager_integration.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_manager_integration_params.yaml
  )
  ament_target_dependencies(test_manager_integration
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
  set_tests_properties(test_manager_integration PROPERTIES TIMEOUT 120)

  # test admittance controller function
  add_rostest_with_parameters_gmock(test_admittance_controller
    test/test_admittance_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_params.yaml
  )
  target_link_libraries(test_admittance_controller admittance_controller)
  ament_target_dependencies(test_admittance_controller
    control_msgs
    controller_interface
    hardware_interface
    ros2_control_test_assets
  )
  # 控制器回归测试包含大量 ROS 节点生命周期用例，串行执行已接近默认 60s；
  # 增加超时余量，避免机器负载导致整包测试被误判为超时。
  set_tests_properties(test_admittance_controller PROPERTIES TIMEOUT 180)
  # 该用例重载全局 operator new/delete 统计控制周期分配；GCC 会把 malloc/free
  # 误报为 new/delete 不匹配。
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(test_admittance_controller PRIVATE -Wno-mismatched-new-delete)
  endif()

  # 停止生成器测试不初始化 rclcpp、不创建节点、不使用等待。
  ament_add_gmock(test_stop_generator
    test/test_stop_generator.cpp
  )
  target_link_libraries(test_stop_generator admittance_stop)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(test_stop_generator PRIVATE -Wno-mismatched-new-delete)
  endif()

  # 执行状态机测试只使用人工事件推进，不初始化 rclcpp、不创建节点。
  ament_add_gmock(test_execution_state_machine
    test/test_execution_state_machine.cpp
  )
  target_link_libraries(test_execution_state_machine admittance_execution)

  # 公共执行库的命令历史、最终检查与制动可行性测试；只链接导出库。
  ament_add_gmock(test_execution_common
    test/test_execution_common.cpp
  )
  target_link_libraries(test_execution_common admittance_execution)

  # 核心测试只用普通 C++/Eigen，不初始化 rclcpp、不创建节点。
  ament_add_gmock(test_admittance_core
    test/test_admittance_core.cpp
  )
  target_link_libraries(test_admittance_core
    admittance_core
    Eigen3::Eigen)

  # 新旧实现多周期对照（基线 2a4a5d9），同样不依赖 ROS 运行时。
  ament_add_gmock(test_admittance_equivalence
    test/test_admittance_equivalence.cpp
  )
  target_link_libraries(test_admittance_equivalence
    admittance_core
    Eigen3::Eigen)

  # 纯导纳运行模块：不初始化 rclcpp、不加载插件；对照独立组件管线并覆盖
  # 候选生命周期、失败阶段和限值解析。
  ament_add_gmock(test_admittance_runtime
    test/test_admittance_runtime.cpp
  )
  target_link_libraries(test_admittance_runtime
    admittance_execution
    Eigen3::Eigen)

  # 适配器初始化契约：失败后不得 ready，计算入口必须拒绝调用。
  ament_add_gmock(test_kinematics_adapter
    test/test_kinematics_adapter.cpp
  )
  target_link_libraries(test_kinematics_adapter
    admittance_controller
    Eigen3::Eigen)

  # 纯运动学契约与现有 KDL 适配器的 FK/双向雅可比对照（6/7 轴）。
  ament_add_gmock(test_kinematics_contract
    test/test_kinematics_contract.cpp
  )
  target_link_libraries(test_kinematics_contract
    admittance_controller
    Eigen3::Eigen)
  ament_target_dependencies(test_kinematics_contract rclcpp)

  # 真实 KDL 模型下的运行模块对照：独立组件管线 vs AdmittanceRuntime。
  ament_add_gmock(test_admittance_runtime_ros
    test/test_admittance_runtime_ros.cpp
  )
  target_link_libraries(test_admittance_runtime_ros
    admittance_controller
    Eigen3::Eigen)
  ament_target_dependencies(test_admittance_runtime_ros rclcpp)
endif()

install(
  DIRECTORY include/
  DESTINATION include/admittance_controller
)

install(TARGETS admittance_core admittance_stop admittance_execution admittance_controller admittance_controller_parameters
  EXPORT export_admittance_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

ament_export_targets(export_admittance_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_export_dependencies(Eigen3)
ament_package()
