cmake_minimum_required(VERSION 3.0.2)
project(dmpc)

## 编译为 C++11
add_compile_options(-std=c++11)

## 查找 catkin 包依赖
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  search_env
)

###################################
## catkin 配置 ##
###################################

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES dmpc
  CATKIN_DEPENDS roscpp std_msgs search_env
)

###################################
## 头文件与源文件 ##
###################################

## 包含头文件路径
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ../../openGA/src 
)

## 编译库文件 (假设源码为 src/dmpc.cpp，头文件为 include/dmpc/dmpc.h)
add_library(${PROJECT_NAME}
  src/dmpc.cpp
)

add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

## 可选：添加节点可执行程序（如你之后有 search_node.cpp 需要调用 DMPC）
# add_executable(search_node src/search_node.cpp)
# target_link_libraries(search_node
#   ${PROJECT_NAME}
#   ${catkin_LIBRARIES}
# )
