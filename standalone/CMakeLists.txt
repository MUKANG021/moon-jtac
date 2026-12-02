cmake_minimum_required(VERSION 3.16)
project(JtacPortableBaseline LANGUAGES CXX)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
include(CTest)
set(admittance_source "${CMAKE_CURRENT_SOURCE_DIR}/../src/admittance_controller")
add_library(jtac_portable_admittance STATIC
  "${admittance_source}/src/admittance_core.cpp"
  "${admittance_source}/src/wrench_processor.cpp")
add_library(jtac_portable_execution STATIC
  "${admittance_source}/src/stop_generator.cpp"
  "${admittance_source}/src/execution_state_machine.cpp"
  "${admittance_source}/src/brake_feasibility.cpp")
foreach(target IN ITEMS jtac_portable_admittance jtac_portable_execution)
  target_compile_features(${target} PUBLIC cxx_std_17)
  target_include_directories(${target} PUBLIC "${admittance_source}/include")
  set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON)
endforeach()
target_link_libraries(jtac_portable_admittance PUBLIC Eigen3::Eigen)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  foreach(name IN ITEMS admittance_core admittance_equivalence stop_generator execution_state_machine)
    add_executable(test_${name} "${admittance_source}/test/test_${name}.cpp")
    target_link_libraries(test_${name} PRIVATE
      jtac_portable_admittance jtac_portable_execution GTest::gtest_main)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
endif()
