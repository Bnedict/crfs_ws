cmake_minimum_required(VERSION 3.0.2)
project(sensor_porperty)

find_package(catkin REQUIRED COMPONENTS
    roscpp
)
find_package(Eigen3 REQUIRED)

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES sensor_porperty
    CATKIN_DEPENDS roscpp
)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

add_library(sensor_porperty
    src/SensorPorperty.cpp
)

target_link_libraries(sensor_porperty
    ${catkin_LIBRARIES}
    Eigen3::Eigen
)