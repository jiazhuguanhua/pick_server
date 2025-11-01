cmake_minimum_required(VERSION 3.0.2)
project(pick_server)

find_package(catkin REQUIRED COMPONENTS
  rospy
  actionlib
  actionlib_msgs
  message_generation
  std_msgs
  geometry_msgs
  mavros_msgs
  gripper_controller
  cam_tracker
)

## Generate actions
add_action_files(
  DIRECTORY action
  FILES Pick.action
)

## Generate added messages and services
generate_messages(
  DEPENDENCIES
  actionlib_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    actionlib
    actionlib_msgs
    message_runtime
    std_msgs
    geometry_msgs
    mavros_msgs
    gripper_controller
    cam_tracker
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Install Python scripts
catkin_install_python(PROGRAMS
  scripts/pick_server_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
