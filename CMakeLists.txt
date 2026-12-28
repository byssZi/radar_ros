cmake_minimum_required(VERSION 3.0.2)
project(radar_ros)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  nav_msgs
  std_msgs
  message_generation
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# find_package 会把 PATH 中每个 bin 目录反推成搜索前缀，conda 环境下会优先选中 Anaconda 自带的新版 yaml-cpp
# （与系统 GCC 的 GLIBCXX 不匹配，链接失败），因此只在系统路径和 CMAKE_PREFIX_PATH 中查找
set(CMAKE_FIND_USE_SYSTEM_ENVIRONMENT_PATH OFF)
find_package(yaml-cpp REQUIRED)
unset(CMAKE_FIND_USE_SYSTEM_ENVIRONMENT_PATH)
## Generate messages in the 'msg' folder
add_message_files(
  FILES
  Object.msg
  ObjectList.msg
  Cluster.msg
  ClusterList.msg
  Localization.msg
  Ins.msg
  ChassisReport.msg
  RadarStatus.msg
)
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  nav_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs std_msgs message_runtime tf2 tf2_ros tf2_geometry_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(radar_ros_node
  src/radar_candrive.cpp
  src/ars408_driver.cpp
  src/ars408_protocol.cpp
  src/extrinsic.cpp
)
add_dependencies(radar_ros_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(radar_ros_node ${catkin_LIBRARIES} yaml-cpp)

#############
## Install ##
#############

install(TARGETS radar_ros_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
