cmake_minimum_required(VERSION 3.16)
project(JtacPortableBaseline LANGUAGES CXX)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
include(CTest)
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
foreach(target IN ITEMS jtac_portable_admittance jtac_portable_execution)
  target_compile_features(${target} PUBLIC cxx_std_17)
  target_include_directories(${target} PUBLIC "${admittance_source}/include")
  set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON)
endforeach()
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
target_compile_features(jtac_portable_trajectory PUBLIC cxx_std_17)
target_include_directories(jtac_portable_trajectory PUBLIC
  "${admittance_source}/include"
  "${moon_source}/include")
set_target_properties(jtac_portable_trajectory PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(jtac_portable_trajectory PUBLIC jtac_portable_execution)

# 纯 JtacCore：生命周期、输入管理与预分配运行状态。
add_library(jtac_portable_core STATIC
  "${moon_source}/src/jtac_core.cpp")
target_compile_features(jtac_portable_core PUBLIC cxx_std_17)
target_include_directories(jtac_portable_core PUBLIC
  "${admittance_source}/include"
  "${moon_source}/include")
set_target_properties(jtac_portable_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(jtac_portable_core PUBLIC
  jtac_portable_trajectory
  Eigen3::Eigen)

# 纯类型头编译边界：不链接旧包，也不暴露任何 ROS 头路径。
# 若纯头意外包含 ROS，本目标在普通 CMake 构建中直接失败。
add_library(jtac_pure_types_compile_check OBJECT
  pure_types_compile_check.cpp)
target_compile_features(jtac_pure_types_compile_check PUBLIC cxx_std_17)
target_include_directories(jtac_pure_types_compile_check PRIVATE
  "${admittance_source}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/../src/moon_jtac_controller/include")
target_link_libraries(jtac_pure_types_compile_check PRIVATE Eigen3::Eigen)
if(BUILD_TESTING)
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
