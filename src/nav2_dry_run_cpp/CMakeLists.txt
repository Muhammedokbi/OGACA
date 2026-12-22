cmake_minimum_required(VERSION 3.8)
project(nav2_dry_run_cpp)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_dry_run_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
# ZED SDK + CUDA yalnizca kamera gozlemcisi icin gerekir. Bulunamazsa
# kamera hedefleri atlanir; Nav2, guvenlik ve telemetri dugumleri yine derlenir.
option(OGACA_WITH_ZED "ZED kamera engel gozlemcisini derle" ON)
if(OGACA_WITH_ZED)
  find_package(ZED 5 QUIET)
  find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs)
  find_path(CUDA_DRIVER_INCLUDE_DIR cuda.h
    HINTS /usr/local/cuda /usr/local/cuda-12.8
    PATH_SUFFIXES include targets/x86_64-linux/include)
  if(NOT ZED_FOUND OR NOT OpenCV_FOUND OR NOT CUDA_DRIVER_INCLUDE_DIR)
    message(WARNING "ZED SDK / OpenCV / CUDA bulunamadi: zed_obstacle_observer derlenmeyecek")
    set(OGACA_WITH_ZED OFF)
  endif()
endif()

set(OGACA_RUST_CORE_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/target/release/libogaca_ui_core.so")
if(NOT EXISTS "${OGACA_RUST_CORE_LIBRARY}")
  message(FATAL_ERROR "Build ogaca_ui_core before this package: ${OGACA_RUST_CORE_LIBRARY}")
endif()
add_library(ogaca_ui_core SHARED IMPORTED GLOBAL)
set_target_properties(ogaca_ui_core PROPERTIES
  IMPORTED_LOCATION "${OGACA_RUST_CORE_LIBRARY}")
set(OGACA_RUST_TRAFFIC_SIGN_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/target/release/libtraffic_sign_core.so")
if(NOT EXISTS "${OGACA_RUST_TRAFFIC_SIGN_LIBRARY}")
  message(FATAL_ERROR "Build traffic_sign_core before this package: ${OGACA_RUST_TRAFFIC_SIGN_LIBRARY}")
endif()
add_library(ogaca_traffic_sign_core SHARED IMPORTED GLOBAL)
set_target_properties(ogaca_traffic_sign_core PROPERTIES
  IMPORTED_LOCATION "${OGACA_RUST_TRAFFIC_SIGN_LIBRARY}")

if(OGACA_WITH_ZED)
add_library(ogaca_zed_camera SHARED src/zed_camera_adapter.cpp)
target_compile_features(ogaca_zed_camera PUBLIC cxx_std_17)
target_include_directories(ogaca_zed_camera PRIVATE
  ${ZED_INCLUDE_DIRS}
  ${CUDA_DRIVER_INCLUDE_DIR})
target_link_libraries(ogaca_zed_camera PRIVATE ${ZED_LIBRARIES})
set_target_properties(ogaca_zed_camera PROPERTIES
  INSTALL_RPATH "/usr/local/zed/lib")

add_executable(zed_obstacle_observer src/zed_obstacle_observer.cpp)
target_compile_features(zed_obstacle_observer PUBLIC cxx_std_17)
target_include_directories(zed_obstacle_observer PRIVATE
  ${OpenCV_INCLUDE_DIRS}
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(zed_obstacle_observer
  ogaca_zed_camera ogaca_traffic_sign_core ogaca_ui_core ${OpenCV_LIBS})
set_target_properties(zed_obstacle_observer PROPERTIES
  INSTALL_RPATH "$ORIGIN;$ORIGIN/../../../../rust/target/release;/usr/local/zed/lib")
# ZED's shared library uses NVIDIA driver libraries supplied at GPU-container
# runtime; those driver-only symbols are absent from the build container.
set_property(TARGET zed_obstacle_observer APPEND_STRING PROPERTY LINK_FLAGS
  " -Wl,--allow-shlib-undefined")
install(TARGETS ogaca_zed_camera zed_obstacle_observer DESTINATION lib/${PROJECT_NAME})
endif()

add_executable(forward_only_filter src/forward_only_filter.cpp)
target_compile_features(forward_only_filter PUBLIC cxx_std_17)
ament_target_dependencies(forward_only_filter rclcpp geometry_msgs)
target_include_directories(forward_only_filter PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(forward_only_filter ogaca_ui_core)
set_target_properties(forward_only_filter PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

add_executable(remaining_plan_publisher src/remaining_plan_publisher.cpp)
target_compile_features(remaining_plan_publisher PUBLIC cxx_std_17)
ament_target_dependencies(remaining_plan_publisher rclcpp nav_msgs)

add_executable(command_reporter src/command_reporter.cpp)
target_compile_features(command_reporter PUBLIC cxx_std_17)
ament_target_dependencies(command_reporter rclcpp geometry_msgs nav_msgs std_msgs)
target_include_directories(command_reporter PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(command_reporter ogaca_ui_core)
set_target_properties(command_reporter PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

# Araç sürüş döngüsü (eski navigation/main.py): GPS rota takibi + MQTT komutları
add_executable(gps_surus src/gps_surus.cpp)
target_compile_features(gps_surus PUBLIC cxx_std_17)
ament_target_dependencies(gps_surus rclcpp geometry_msgs sensor_msgs std_msgs mavros_msgs nav2_dry_run_msgs)
target_include_directories(gps_surus PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(gps_surus ogaca_ui_core)
set_target_properties(gps_surus PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

add_executable(safety_gate src/safety_gate.cpp)
target_compile_features(safety_gate PUBLIC cxx_std_17)
ament_target_dependencies(safety_gate rclcpp geometry_msgs sensor_msgs std_msgs)
target_include_directories(safety_gate PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(safety_gate ogaca_ui_core)
set_target_properties(safety_gate PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

foreach(goal_name navgoal_abs navgoal_rel navgoal_gps)
  add_executable(${goal_name} src/nav_goal.cpp)
  target_compile_features(${goal_name} PUBLIC cxx_std_17)
  ament_target_dependencies(${goal_name}
    rclcpp rclcpp_action nav2_msgs nav_msgs sensor_msgs)
  target_include_directories(${goal_name} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
  target_link_libraries(${goal_name} ogaca_ui_core)
  set_target_properties(${goal_name} PROPERTIES
    INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")
endforeach()

add_executable(mavros_odom_bridge src/mavros_odom_bridge.cpp)
target_compile_features(mavros_odom_bridge PUBLIC cxx_std_17)
ament_target_dependencies(mavros_odom_bridge rclcpp nav_msgs tf2_ros)
target_include_directories(mavros_odom_bridge PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(mavros_odom_bridge ogaca_ui_core)
set_target_properties(mavros_odom_bridge PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

add_executable(stable_gps_path_publisher src/stable_gps_path_publisher.cpp)
target_compile_features(stable_gps_path_publisher PUBLIC cxx_std_17)
ament_target_dependencies(stable_gps_path_publisher rclcpp nav_msgs nav2_dry_run_msgs
  sensor_msgs tf2 tf2_ros)
target_include_directories(stable_gps_path_publisher PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(stable_gps_path_publisher ogaca_ui_core)
set_target_properties(stable_gps_path_publisher PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

add_executable(gps_fix_odom_bridge src/gps_fix_odom_bridge.cpp)
target_compile_features(gps_fix_odom_bridge PUBLIC cxx_std_17)
ament_target_dependencies(gps_fix_odom_bridge rclcpp geometry_msgs nav_msgs sensor_msgs
  std_msgs mavros_msgs tf2_ros)
target_include_directories(gps_fix_odom_bridge PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(gps_fix_odom_bridge ogaca_ui_core)
set_target_properties(gps_fix_odom_bridge PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

add_executable(gps_route_recorder src/gps_route_recorder.cpp)
target_compile_features(gps_route_recorder PUBLIC cxx_std_17)
ament_target_dependencies(gps_route_recorder rclcpp geometry_msgs sensor_msgs)
target_include_directories(gps_route_recorder PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(gps_route_recorder ogaca_ui_core)
set_target_properties(gps_route_recorder PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

add_executable(operator_telemetry_bridge src/operator_telemetry_bridge.cpp)
target_compile_features(operator_telemetry_bridge PUBLIC cxx_std_17)
ament_target_dependencies(operator_telemetry_bridge rclcpp geometry_msgs nav_msgs
  nav2_dry_run_msgs sensor_msgs std_msgs mavros_msgs)
target_include_directories(operator_telemetry_bridge PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../rust/include")
target_link_libraries(operator_telemetry_bridge ogaca_ui_core)
set_target_properties(operator_telemetry_bridge PROPERTIES
  INSTALL_RPATH "$ORIGIN/../../../../rust/target/release")

install(TARGETS
  forward_only_filter
  remaining_plan_publisher
  command_reporter
  gps_surus
  safety_gate
  navgoal_abs
  navgoal_rel
  navgoal_gps
  mavros_odom_bridge
  stable_gps_path_publisher
  gps_fix_odom_bridge
  gps_route_recorder
  operator_telemetry_bridge
  DESTINATION lib/${PROJECT_NAME})
ament_package()
