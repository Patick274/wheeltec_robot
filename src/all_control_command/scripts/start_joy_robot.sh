#!/bin/bash
# 手柄机器人整栈启动包装(systemd调用):
# source ROS与工作区环境后启动 start_all_joy(底盘+升降+手柄+平板配对接口,不带键盘)。
# 启动前自检由 systemd ExecStartPre 单独执行,见 robot_preflight.sh。
source /opt/ros/noetic/setup.bash || exit 1
source "$HOME/wheeltec_robot/devel/setup.bash" || exit 1
exec roslaunch all_control_command start_all_joy.launch web:=true
