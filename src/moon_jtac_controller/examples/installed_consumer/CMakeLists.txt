cmake_minimum_required(VERSION 3.16)
project(MoonJtacInstalledConsumer LANGUAGES CXX)

find_package(MoonJtac CONFIG REQUIRED)

add_executable(core_consumer core_consumer.cpp)
target_link_libraries(core_consumer PRIVATE MoonJtac::core)

add_executable(admittance_consumer admittance_consumer.cpp)
target_link_libraries(admittance_consumer PRIVATE MoonJtac::admittance)
