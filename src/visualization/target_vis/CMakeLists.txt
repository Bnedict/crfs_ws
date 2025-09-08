cmake_minimum_required(VERSION 3.0.2)
project(target_decy)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  visualization_msgs
)

add_message_files(
  FILES
  Target.msg
  TargetArray.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime roscpp rospy std_msgs visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(target_move src/target_move.cpp)
target_link_libraries(target_move ${catkin_LIBRARIES})
add_dependencies(target_move ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_executable(target_visualization src/target_visualization.cpp)
target_link_libraries(target_visualization ${catkin_LIBRARIES})
add_dependencies(target_visualization ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})