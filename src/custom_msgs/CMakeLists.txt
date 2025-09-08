cmake_minimum_required(VERSION 3.0.2)
project(custom_msgs)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  message_generation
)

## 声明消息文件
add_message_files(
  FILES
  TargetInfo.msg
  CommunicationData.msg
  AgentState.msg
  AgentStateList.msg
  ObjectComputation.msg
  ObjectLocation.msg
)

## 自动生成消息
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

## 声明 catkin 包
catkin_package(
  CATKIN_DEPENDS message_runtime roscpp std_msgs
)


