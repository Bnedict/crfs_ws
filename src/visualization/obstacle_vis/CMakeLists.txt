cmake_minimum_required(VERSION 3.0.2)
project(obstacle_decy)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  message_generation
  visualization_msgs
)

add_message_files(
  FILES
  Obstacle.msg
  ObstacleArray.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  visualization_msgs  # 添加对visualization_msgs的依赖
)

catkin_package(
  CATKIN_DEPENDS
    message_runtime
    roscpp
    std_msgs
    visualization_msgs
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  include
)

add_executable(obstacle_node src/obstacle_node.cpp)
target_link_libraries(obstacle_node ${catkin_LIBRARIES})
add_dependencies(obstacle_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(obstacle_visualization src/obstacle_visualization.cpp)
target_link_libraries(obstacle_visualization ${catkin_LIBRARIES})
add_dependencies(obstacle_visualization ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

