cmake_minimum_required(VERSION 3.0.2)
project(mission_vision)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  nav_msgs
  mavros_msgs
  message_generation
)

add_service_files(
  FILES
  FindPad.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs mavros_msgs message_runtime
)

catkin_install_python(PROGRAMS
  scripts/vision_node.py
  scripts/run_mission.py
  scripts/fly_to.py
  scripts/snap.py
  scripts/mock_vision.py
  scripts/vision_mission.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
