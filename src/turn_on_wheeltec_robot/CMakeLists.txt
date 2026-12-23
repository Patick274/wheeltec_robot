cmake_minimum_required(VERSION 2.8.3)
project(turn_on_wheeltec_robot)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  geometry_msgs
  message_generation
  nav_msgs
  nav_msgs
  roscpp
  serial
  roslib
  rospy
  sensor_msgs
  std_msgs
  tf
)

# ulimit -c unlimited
# ssh firefly@192.168.1.76
add_compile_options(-g -std=c++11)    #-g -> core dumped

catkin_package(
  #INCLUDE_DIRS include
  #LIBRARIES turn_on_wheeltec_robot
  #CATKIN_DEPENDS geometry_msgs message_generation nav_msgs nav_msgs roscpp roslib rospy sensor_msgs std_msgs tf
  #DEPENDS system_lib
)

# defind robot status massage
# command atkin_make -DCATKIN_WHITELIST_PACKAGES="new_msg"
include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
include_directories(include/${PROJECT_NAME})

add_executable(wheeltec_robot_node src/wheeltec_robot.cpp src/Quaternion_Solution.cpp)
target_link_libraries(wheeltec_robot_node ${catkin_LIBRARIES})

install(TARGETS wheeltec_robot_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch param_common costmap_common_params map urdf configuration_files
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS scripts/outdoor_guard.py scripts/field_check.py scripts/rviz_nav_console.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# Pure C++ safety policy tests; no serial port, ROS master or motor access.
if(CATKIN_ENABLE_TESTING)
  add_executable(lift_motion_gate_test test/lift_motion_gate_test.cpp)
  foreach(case wait_for_permit permit_timeout command_timeout feedback_timeout zero_and_cooldown tiny_command invalid_command overspeed old_process uncommanded_motion)
    add_test(NAME lift_gate_${case} COMMAND lift_motion_gate_test ${case})
  endforeach()
endif()
