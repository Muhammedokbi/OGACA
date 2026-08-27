cmake_minimum_required(VERSION 3.16)
project(ogaca_surus_koprusu CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_dry_run_msgs REQUIRED)

add_executable(ogaca_surus_koprusu ogaca_surus_koprusu.cpp)
target_compile_features(ogaca_surus_koprusu PRIVATE cxx_std_17)
target_compile_options(ogaca_surus_koprusu PRIVATE -Wall -Wextra)
target_link_libraries(ogaca_surus_koprusu
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${nav2_dry_run_msgs_TARGETS}
)
