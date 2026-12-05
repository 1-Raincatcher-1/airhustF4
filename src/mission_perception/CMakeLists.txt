cmake_minimum_required(VERSION 3.0.2)
project(mission_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  pcl_ros
  pcl_conversions
  tf2_ros
  tf2_sensor_msgs
  mission_msgs
)

find_package(PCL REQUIRED COMPONENTS common io filters segmentation search)

catkin_package(
  CATKIN_DEPENDS
    roscpp std_msgs sensor_msgs geometry_msgs visualization_msgs
    pcl_ros pcl_conversions tf2_ros tf2_sensor_msgs mission_msgs
  DEPENDS PCL
)

include_directories(${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(mission_perception_node src/mission_perception_node.cpp)
target_link_libraries(mission_perception_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(mission_perception_node ${catkin_EXPORTED_TARGETS})