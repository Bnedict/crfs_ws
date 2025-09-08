cmake_minimum_required(VERSION 3.0.2)
project(search_manager)

# 查找依赖的 ROS 包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  grid_data_visualization
  search_env
  dmpc
  quadrotor_msgs
  cmake_utils
)

# 查找 Eigen3
find_package(Eigen3 REQUIRED)


# 手动设置 Dubins2d 包的路径
set(dubins2d_DIR "/home/wf/CSRF_ws/src/Dubins2d/cmake")
find_package(dubins2d REQUIRED)

# # 添加消息文件
# add_message_files(
#    FILES
#    AgentState.msg
#    AgentStateList.msg
#    TargetInfo.msg
#    CommunicationData.msg
# )

# # 生成消息
# generate_messages(
#    DEPENDENCIES
#    std_msgs
# )

# 配置 catkin 包
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy std_msgs message_runtime search_env dmpc
)

# 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
  ${dubins2d_INCLUDE_DIRS}
  ../../openGA/src

)

# 定义可执行文件
add_executable(search_manager src/search_manager.cpp src/search_node.cpp src/GA_globle.cpp)

# 链接库
target_link_libraries(search_manager
   ${catkin_LIBRARIES}
   Eigen3::Eigen
   ${dubins2d_LIBRARIES}
)

set(CMAKE_BUILD_TYPE Debug)




