cmake_minimum_required(VERSION 3.0.2)
project(insulator_vision)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  mavros_msgs
  tf2_ros
  tf2_geometry_msgs
)

catkin_python_setup()

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

catkin_install_python(PROGRAMS
  scripts/inspector_node
  scripts/flight_inspector_node.py
  scripts/run_mission.py
  scripts/insulator_cli
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})