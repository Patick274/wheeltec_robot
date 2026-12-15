cmake_minimum_required(VERSION 3.0.2)
project(all_control_command)
find_package(catkin REQUIRED)
catkin_package()
install(FILES OUTDOOR.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS scripts/robot_preflight.sh scripts/start_joy_robot.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
