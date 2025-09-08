cmake_minimum_required(VERSION 3.0.2)
project(dubins2d)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
)

## Declare a catkin package
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES Dubins2d
  CATKIN_DEPENDS roscpp std_msgs
)

## Specify additional locations of header files
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Add libraries
add_library(Dubins2d src/DubinsManeuver2d.cpp)

## Add the executables
add_executable(test_node src/test.cpp)
target_link_libraries(test_node ${catkin_LIBRARIES} Dubins2d)