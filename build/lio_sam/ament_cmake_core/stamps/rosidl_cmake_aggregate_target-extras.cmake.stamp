# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target lio_sam::lio_sam
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${lio_sam_TARGETS}.
if(lio_sam_TARGETS AND NOT TARGET lio_sam::lio_sam)
  add_library(lio_sam::lio_sam INTERFACE IMPORTED)
  set_target_properties(lio_sam::lio_sam PROPERTIES
    INTERFACE_LINK_LIBRARIES "${lio_sam_TARGETS}")
endif()
