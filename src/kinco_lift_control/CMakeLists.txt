cmake_minimum_required(VERSION 3.0.2)
project(kinco_lift_control)
# 编译自定义ROS服务;控制逻辑本身是Python,不构建C++电机程序.
find_package(catkin REQUIRED COMPONENTS message_generation rospy std_msgs std_srvs geometry_msgs nav_msgs dynamic_reconfigure)
catkin_python_setup()
add_service_files(FILES MoveLift.srv JogLift.srv MoveTopHeight.srv UpdateSpeedZones.srv TabletLift.srv)
generate_messages()
generate_dynamic_reconfigure_options(cfg/LiftSpeedZones.cfg cfg/BaseSpeed.cfg)
catkin_package(CATKIN_DEPENDS message_runtime rospy std_msgs std_srvs geometry_msgs nav_msgs dynamic_reconfigure)
catkin_install_python(PROGRAMS scripts/lift_node.py scripts/lift_keyboard.py scripts/probe_drive.py scripts/diagnose_can.py scripts/param_tuner.py scripts/web_param_server.py
  scripts/combined_keyboard.py scripts/quick_home.py scripts/emergency_home.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config docs web DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES scripts/lift_watch.py DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(FILES README.md explain.yaml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
