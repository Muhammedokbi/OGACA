cmake_minimum_required(VERSION 3.16)
project(merve_surus_koprusu CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_dry_run_msgs REQUIRED)

add_executable(merve_surus_koprusu merve_surus_koprusu.cpp)
target_compile_features(merve_surus_koprusu PRIVATE cxx_std_17)
target_compile_options(merve_surus_koprusu PRIVATE -Wall -Wextra)
target_link_libraries(merve_surus_koprusu
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${nav2_dry_run_msgs_TARGETS}
)
