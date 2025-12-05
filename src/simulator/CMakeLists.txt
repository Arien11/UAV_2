cmake_minimum_required(VERSION 3.10)
project(simulator)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  rviz
  std_msgs
  sensor_msgs
  nav_msgs
  tf2
  gazebo_ros
  # pcl_conversions
  # pcl_ros
  cv_bridge
)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenMP)
find_package(yaml-cpp REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES simulator
  CATKIN_DEPENDS roscpp rospy sensor_msgs tf2 
  DEPENDS OpenCV
#  DEPENDS system_lib
)

###########
## Build ##
###########

include_directories(
  include
  include/simulator
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

# ----- 定义外部依赖库 ----- #
add_library(simulator
  src/pointcloud_publisher.cpp
  src/sensor_simulator.cpp
  src/grid_map.cpp
)

target_link_libraries(simulator
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${yaml-cpp_LIBRARIES}
)

# ----- 定义功能包的可执行文件 ----- #
add_executable(test_sensor
  src/test_sensor.cpp
)
target_link_libraries(test_sensor
  simulator
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)


