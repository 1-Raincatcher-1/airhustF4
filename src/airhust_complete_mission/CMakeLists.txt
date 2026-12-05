cmake_minimum_required(VERSION 3.0.2)
project(airhust_complete_mission)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  nav_msgs
  sensor_msgs
  mission_msgs
  livox_ros_driver2
  mission_vision
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS scripts/spawn_random.py
  scripts/cloud_relay.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(flight_node src/flight_node.cpp)
target_link_libraries(flight_node ${catkin_LIBRARIES})

add_executable(dwa_node src/dwa_node.cpp)
target_link_libraries(dwa_node ${catkin_LIBRARIES})
add_dependencies(dwa_node ${catkin_EXPORTED_TARGETS})
add_dependencies(dwa_node mission_msgs_generate_messages_cpp)
add_dependencies(dwa_node mission_vision_generate_messages_cpp)

install(DIRECTORY launch worlds models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
