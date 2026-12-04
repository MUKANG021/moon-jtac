cmake_minimum_required(VERSION 3.16)
project(MoonJtac VERSION 1.0.0 LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# 独立纯入口。ROS 构建仍由 colcon 使用 src/ 下的包；统一根入口在
# 第 12 步合并后接管。这里显式拒绝会在后台拉入 ROS 的组合。
option(JTAC_BUILD_TESTS "Build pure unit tests" ON)
option(JTAC_BUILD_EXAMPLES "Build non-ROS examples" ON)
option(JTAC_BUILD_ROS "Build the ROS plugin through this entry (step 12)" OFF)
option(JTAC_BUILD_LEGACY_PLUGIN "Build the legacy admittance plugin" OFF)
if(JTAC_BUILD_LEGACY_PLUGIN)
  message(FATAL_ERROR
    "JTAC_BUILD_LEGACY_PLUGIN=ON requires ROS; use colcon until the merged "
    "package entry lands in step 12.")
endif()
if(JTAC_BUILD_ROS)
  message(FATAL_ERROR
    "JTAC_BUILD_ROS=ON is reserved for the merged package entry (step 12). "
    "Use colcon/verify_ros.sh for the current ROS build; this pure entry "
    "never searches for ament/ROS.")
endif()

set(admittance_source "${CMAKE_CURRENT_SOURCE_DIR}/../src/admittance_controller")
set(moon_source "${CMAKE_CURRENT_SOURCE_DIR}/../src/moon_jtac_controller")

add_library(jtac_portable_admittance STATIC
  "${admittance_source}/src/admittance_core.cpp"
  "${admittance_source}/src/wrench_processor.cpp")
add_library(jtac_portable_execution STATIC
  "${admittance_source}/src/stop_generator.cpp"
  "${admittance_source}/src/execution_state_machine.cpp"
  "${admittance_source}/src/command_history.cpp"
  "${admittance_source}/src/kinematics_contract.cpp"
  "${admittance_source}/src/admittance_runtime.cpp"
  "${admittance_source}/src/brake_feasibility.cpp")

set_target_properties(jtac_portable_admittance PROPERTIES
  EXPORT_NAME admittance
  POSITION_INDEPENDENT_CODE ON)
set_target_properties(jtac_portable_execution PROPERTIES
  EXPORT_NAME execution
  POSITION_INDEPENDENT_CODE ON)
target_compile_features(jtac_portable_admittance PUBLIC cxx_std_17)
target_compile_features(jtac_portable_execution PUBLIC cxx_std_17)
target_include_directories(jtac_portable_admittance PUBLIC
  "$<BUILD_INTERFACE:${admittance_source}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_include_directories(jtac_portable_execution PUBLIC
  "$<BUILD_INTERFACE:${admittance_source}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(jtac_portable_admittance PUBLIC Eigen3::Eigen)
target_link_libraries(jtac_portable_execution PUBLIC
  jtac_portable_admittance
  Eigen3::Eigen)

# 纯轨迹子模块：校验、容差和采样；不包含 ROS 头或 ROS 链接依赖。
add_library(jtac_portable_trajectory STATIC
  "${moon_source}/src/trajectory_validator.cpp"
  "${moon_source}/src/trajectory_tolerances.cpp"
  "${moon_source}/src/trajectory_sampler.cpp"
  "${moon_source}/src/goal_management.cpp"
  "${moon_source}/src/configuration_record.cpp"
  "${moon_source}/src/goal_ledger.cpp"
  "${moon_source}/src/parameter_snapshot.cpp"
  "${moon_source}/src/feedback_snapshot.cpp"
  "${moon_source}/src/jtac_configuration.cpp"
  "${moon_source}/src/cycle_clock.cpp"
  "${moon_source}/src/admittance_runtime_adapter.cpp")
set_target_properties(jtac_portable_trajectory PROPERTIES
  EXPORT_NAME trajectory
  POSITION_INDEPENDENT_CODE ON)
target_compile_features(jtac_portable_trajectory PUBLIC cxx_std_17)
target_include_directories(jtac_portable_trajectory PUBLIC
  "$<BUILD_INTERFACE:${admittance_source}/include>"
  "$<BUILD_INTERFACE:${moon_source}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(jtac_portable_trajectory PUBLIC jtac_portable_execution)

# 纯 JtacCore：生命周期、输入管理与预分配运行状态。
add_library(jtac_portable_core STATIC
  "${moon_source}/src/jtac_core.cpp")
set_target_properties(jtac_portable_core PROPERTIES
  EXPORT_NAME core
  POSITION_INDEPENDENT_CODE ON)
target_compile_features(jtac_portable_core PUBLIC cxx_std_17)
target_include_directories(jtac_portable_core PUBLIC
  "$<BUILD_INTERFACE:${admittance_source}/include>"
  "$<BUILD_INTERFACE:${moon_source}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_link_libraries(jtac_portable_core PUBLIC
  jtac_portable_trajectory
  Eigen3::Eigen)

add_library(MoonJtac::admittance ALIAS jtac_portable_admittance)
add_library(MoonJtac::execution ALIAS jtac_portable_execution)
add_library(MoonJtac::trajectory ALIAS jtac_portable_trajectory)
add_library(MoonJtac::core ALIAS jtac_portable_core)

# 纯类型头编译边界：不链接旧包，也不暴露任何 ROS 头路径。
# 若纯头意外包含 ROS，本目标在普通 CMake 构建中直接失败。
add_library(jtac_pure_types_compile_check OBJECT
  pure_types_compile_check.cpp)
target_compile_features(jtac_pure_types_compile_check PUBLIC cxx_std_17)
target_include_directories(jtac_pure_types_compile_check PRIVATE
  "${admittance_source}/include"
  "${moon_source}/include")
target_link_libraries(jtac_pure_types_compile_check PRIVATE Eigen3::Eigen)

if(JTAC_BUILD_EXAMPLES)
  enable_testing()
  add_executable(pure_jtac_demo examples/pure_jtac_demo.cpp)
  target_link_libraries(pure_jtac_demo PRIVATE MoonJtac::core)
  add_test(NAME pure_jtac_demo COMMAND pure_jtac_demo)
endif()

if(JTAC_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  foreach(name IN ITEMS admittance_core admittance_equivalence admittance_runtime stop_generator execution_state_machine execution_common)
    add_executable(test_${name} "${admittance_source}/test/test_${name}.cpp")
    target_link_libraries(test_${name} PRIVATE
      jtac_portable_admittance jtac_portable_execution GTest::gtest_main Threads::Threads)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
  add_executable(test_trajectory_pure "${moon_source}/test/test_trajectory_pure.cpp")
  target_link_libraries(test_trajectory_pure PRIVATE
    jtac_portable_trajectory GTest::gtest_main Threads::Threads)
  add_test(NAME trajectory_pure COMMAND test_trajectory_pure)
  add_executable(test_configuration_pure
    "${moon_source}/test/test_configuration_pure.cpp")
  target_link_libraries(test_configuration_pure PRIVATE
    jtac_portable_trajectory GTest::gtest_main Threads::Threads)
  add_test(NAME configuration_pure COMMAND test_configuration_pure)
  add_executable(test_goal_management_pure
    "${moon_source}/test/test_goal_management_pure.cpp")
  target_link_libraries(test_goal_management_pure PRIVATE
    jtac_portable_trajectory jtac_portable_execution
    GTest::gtest_main Threads::Threads)
  add_test(NAME goal_management_pure COMMAND test_goal_management_pure)
  add_executable(test_jtac_core_pure
    "${moon_source}/test/test_jtac_core_pure.cpp")
  target_link_libraries(test_jtac_core_pure PRIVATE
    jtac_portable_core GTest::gtest_main Threads::Threads)
  add_test(NAME jtac_core_pure COMMAND test_jtac_core_pure)
  add_executable(test_admittance_runtime_adapter
    "${moon_source}/test/test_admittance_runtime_adapter.cpp")
  target_link_libraries(test_admittance_runtime_adapter PRIVATE
    jtac_portable_trajectory GTest::gtest_main Threads::Threads)
  add_test(NAME admittance_runtime_adapter COMMAND test_admittance_runtime_adapter)
  # 固定条件性能测量：不注册为 ctest，只在迁移前后用同一份测试夹具
  # 构建并比较；输出见 validation/decoupling/step09fix2_snapshot_rt_dualentry。
  add_executable(measure_core_cycle
    "${moon_source}/test/measure_core_cycle.cpp")
  target_link_libraries(measure_core_cycle PRIVATE
    jtac_portable_core Eigen3::Eigen Threads::Threads)
endif()

# 只安装纯头。ROS 适配头（参数生成、rclcpp、realtime_tools、tf2）不进入
# 独立安装前缀；纯头自身不得依赖它们才能编译。result_mapping.hpp 的声明
# 由依赖 control_msgs 的 ROS 源实现，只编入 ROS 插件，因此留在 ROS 包，
# 不进入纯安装前缀——否则纯消费者能包含但无法链接。
set(MOON_PURE_HEADERS
  admittance_input.hpp
  admittance_runtime_adapter.hpp
  command_sink.hpp
  configuration_record.hpp
  execution_trace.hpp
  feedback_snapshot.hpp
  goal_context.hpp
  goal_ledger.hpp
  goal_management.hpp
  jtac_core.hpp
  parameter_snapshot.hpp
  prepared_trajectory.hpp
  trajectory_polynomial.hpp
  trajectory_sampler.hpp
  trajectory_tolerances.hpp
  trajectory_validator.hpp
  triple_buffer.hpp)
set(MOON_PURE_TYPE_HEADERS
  cycle_clock.hpp
  cycle_interface.hpp
  jtac_configuration.hpp
  trajectory_request.hpp)
set(ADMITTANCE_PURE_HEADERS
  admittance_core.hpp
  admittance_limit_rule.hpp
  admittance_runtime.hpp
  brake_feasibility.hpp
  command_history.hpp
  execution_common.hpp
  execution_state_machine.hpp
  fault_types.hpp
  joint_command_types.hpp
  kinematics_contract.hpp
  stop_generator.hpp
  wrench_processor.hpp)

foreach(header IN LISTS MOON_PURE_HEADERS)
  install(FILES "${moon_source}/include/moon_jtac_controller/${header}"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/moon_jtac_controller")
endforeach()
foreach(header IN LISTS MOON_PURE_TYPE_HEADERS)
  install(FILES "${moon_source}/include/moon_jtac_controller/types/${header}"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/moon_jtac_controller/types")
endforeach()
foreach(header IN LISTS ADMITTANCE_PURE_HEADERS)
  install(FILES "${admittance_source}/include/admittance_controller/${header}"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/admittance_controller")
endforeach()

install(TARGETS
  jtac_portable_admittance
  jtac_portable_execution
  jtac_portable_trajectory
  jtac_portable_core
  EXPORT MoonJtacTargets
  ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
  INCLUDES DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")

install(EXPORT MoonJtacTargets
  FILE MoonJtacTargets.cmake
  NAMESPACE MoonJtac::
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/MoonJtac")

configure_package_config_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/MoonJtacConfig.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/MoonJtacConfig.cmake"
  INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/MoonJtac")
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/MoonJtacConfigVersion.cmake"
  VERSION "${PROJECT_VERSION}"
  COMPATIBILITY SameMajorVersion)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/MoonJtacConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/MoonJtacConfigVersion.cmake"
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/MoonJtac")
