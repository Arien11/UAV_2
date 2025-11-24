cmake_minimum_required(VERSION 3.5)
project(plan_env)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  rviz
  std_msgs
  sensor_msgs
  tf2
)

find_package(PCL 1.7 REQUIRED)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES plan_env
 CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
)

include_directories(
  include
  include/plan_env
  ${catkin_INCLUDE_DIRS}
)

add_library(plan_env 
  src/grid_map.cpp
)


target_link_libraries(plan_env
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
