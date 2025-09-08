cmake_minimum_required(VERSION 3.0.2)
project(detect_visualization)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  tf
  sensor_porperty
)



catkin_package(
  INCLUDE_DIRS include
  LIBRARIES traj_visualization
  CATKIN_DEPENDS roscpp nav_msgs tf sensor_porperty
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${sensor_porperty_INCLUDE_DIRS}
)



add_executable(detect_visualization src/detect_visualization.cpp)
target_link_libraries(detect_visualization 
${catkin_LIBRARIES}
sensor_porperty
)

