cmake_minimum_required(VERSION 3.0.2)
project(grid_data_visualization)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    visualization_msgs
)

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES grid_data_visualization
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    include
)

add_library(grid_data_visualization
    src/GridData_visualiztion.cpp
)

target_link_libraries(grid_data_visualization
    ${catkin_LIBRARIES}
)

install(TARGETS grid_data_visualization
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/
    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
