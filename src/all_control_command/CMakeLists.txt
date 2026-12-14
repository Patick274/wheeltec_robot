cmake_minimum_required(VERSION 3.0.2)
project(all_control_command)
find_package(catkin REQUIRED)
catkin_package()
install(PROGRAMS scripts/robot_preflight.sh scripts/start_joy_robot.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
