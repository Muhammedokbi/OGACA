cmake_minimum_required(VERSION 3.16)
project(operator_ui_cpp)

find_package(ament_cmake REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

add_executable(ogaca_operator_ui_cpp src/main.cpp)
target_compile_features(ogaca_operator_ui_cpp PRIVATE cxx_std_17)
target_compile_options(ogaca_operator_ui_cpp PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(ogaca_operator_ui_cpp PRIVATE Qt6::Widgets)

install(TARGETS ogaca_operator_ui_cpp
  DESTINATION lib/${PROJECT_NAME})

ament_package()
