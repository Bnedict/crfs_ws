cmake_minimum_required(VERSION 3.0.2)
project(search_env)

# 查找依赖的 ROS 包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_porperty
)

# 查找 Eigen3
find_package(Eigen3 REQUIRED)


# 配置 catkin 包
catkin_package(
  INCLUDE_DIRS 
    include
    ${PROJECT_SOURCE_DIR}/../visualization/GridData_visualization/include
  LIBRARIES search_env   # 这里声明 `search_env` 为库
  CATKIN_DEPENDS roscpp rospy sensor_porperty
  DEPENDS Eigen3
)

# 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/../visualization/GridData_visualization/include
)

# 定义 `search_env` 为库
add_library(search_env
  src/search_environment.cpp
)

# 链接库
target_link_libraries(search_env
   ${catkin_LIBRARIES}
   Eigen3::Eigen
)

set(CMAKE_BUILD_TYPE Debug)
