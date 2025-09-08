cmake_minimum_required(VERSION 3.0.2)
project(boundary_vis)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    visualization_msgs
)

catkin_package(
    INCLUDE_DIRS include
    CATKIN_DEPENDS roscpp std_msgs visualization_msgs
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    include
)

# 边界可视化节点
add_executable(boundary_visualization_node
    src/boundary_visualization_node.cpp
    src/boundary_visualizer.cpp
)

target_link_libraries(boundary_visualization_node
    ${catkin_LIBRARIES}
)

# 安装目标
install(TARGETS boundary_visualization_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 安装头文件
install(DIRECTORY include/
    DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

# 安装launch文件
install(DIRECTORY launch/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

# 安装rviz配置文件
install(DIRECTORY rviz/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
)