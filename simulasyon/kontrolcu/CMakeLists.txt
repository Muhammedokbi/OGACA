cmake_minimum_required(VERSION 3.16)
project(ogaca_sim_kontrolcu CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
# Rust sürüş çekirdeği: cd ../../rust && cargo build --release -p ogaca_ui_core
set(OGACA_CORE_DIR ${CMAKE_SOURCE_DIR}/../../rust/target/release)
add_executable(surus surus.cpp)
target_include_directories(surus PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(surus gz-transport13::gz-transport13 gz-msgs10::gz-msgs10
  ${OGACA_CORE_DIR}/libogaca_ui_core.so jpeg)
set_target_properties(surus PROPERTIES BUILD_RPATH ${OGACA_CORE_DIR})
