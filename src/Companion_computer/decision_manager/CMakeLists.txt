cmake_minimum_required(VERSION 3.0.2)
project(manager_cmd)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
# set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_CXX_FLAGS "-std=c++11")
# set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")


find_package(catkin REQUIRED COMPONENTS
  roscpp
  quadrotor_msgs
  cmake_utils
)

find_package(Eigen3 REQUIRED)

# 手动设置 Dubins2d 包的路径
set(dubins2d_DIR "/home/wf/CSRF_ws/src/Dubins2d/cmake")
find_package(dubins2d REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${dubins2d_INCLUDE_DIRS}
)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES lidar_test
#  CATKIN_DEPENDS roscpp std_msgs
#  DEPENDS system_lib
)


add_executable(manager src/manager_cmd.cpp)
target_link_libraries(manager ${catkin_LIBRARIES} ${dubins2d_LIBRARIES})




