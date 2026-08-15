# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target rslidar_msg::rslidar_msg
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${rslidar_msg_TARGETS}.
if(rslidar_msg_TARGETS AND NOT TARGET rslidar_msg::rslidar_msg)
  add_library(rslidar_msg::rslidar_msg INTERFACE IMPORTED)
  set_target_properties(rslidar_msg::rslidar_msg PROPERTIES
    INTERFACE_LINK_LIBRARIES "${rslidar_msg_TARGETS}")
endif()
