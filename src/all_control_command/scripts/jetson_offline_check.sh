#!/usr/bin/env bash
# Jetson offline checks. Never source the robot startup wrapper or start a ROS master.
set -eo pipefail
root="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$root"
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "ROS Noetic missing" >&2
  exit 1
fi
source /opt/ros/noetic/setup.bash
export PYTHONDONTWRITEBYTECODE=1
python3 -m unittest discover -s src/kinco_lift_control/tests
python3 -m unittest discover -s src/turn_on_wheeltec_robot/test
python3 -m unittest discover -s src/usb_cam/test
if [[ "${1:-}" == "--build" ]]; then
  # Isolate build and devel outputs from the live service workspace.
  build="$(mktemp -d "$HOME/phm-check-XXXXXXXX")"
  echo "Isolated build: $build"
  mkdir "$build/src"
  for package in kinco_lift_control turn_on_wheeltec_robot wheeltec_joy_control lsm10_v2 all_control_command usb_cam; do
    ln -s "$root/src/$package" "$build/src/$package"
  done
  cd "$build"
  catkin_make -j2
  catkin_make install -j2
  for exe in lsm10_v2/lsm10_v2_double turn_on_wheeltec_robot/wheeltec_robot_node turn_on_wheeltec_robot/outdoor_guard.py turn_on_wheeltec_robot/field_check.py wheeltec_joy/joycontrol usb_cam/fisheye_cam.py kinco_lift_control/lift_node.py kinco_lift_control/web_param_server.py; do
    test -x "install/lib/$exe" || { echo "missing executable: $exe" >&2; exit 1; }
  done
  for asset in web/index.html web/app.js web/app.css srv/TabletLift.srv; do
    test -s "install/share/kinco_lift_control/$asset" || { echo "missing: $asset" >&2; exit 1; }
  done
  source install/setup.bash
  python3 -c 'from kinco_lift_control.srv import TabletLift; from kinco_lift.tablet_view import Scene'
fi
echo "Offline checks completed. No hardware acceptance."
