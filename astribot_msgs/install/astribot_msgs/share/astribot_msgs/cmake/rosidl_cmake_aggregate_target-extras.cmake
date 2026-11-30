# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target astribot_msgs::astribot_msgs
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${astribot_msgs_TARGETS}.
if(astribot_msgs_TARGETS AND NOT TARGET astribot_msgs::astribot_msgs)
  add_library(astribot_msgs::astribot_msgs INTERFACE IMPORTED)
  set_target_properties(astribot_msgs::astribot_msgs PROPERTIES
    INTERFACE_LINK_LIBRARIES "${astribot_msgs_TARGETS}")
endif()
