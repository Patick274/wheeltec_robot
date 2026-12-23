#!/bin/bash
# 机器人开机自检(start_all_joy 启动前执行,任一失败即退出非零,systemd按策略重试)
# 检查项对应历史踩坑:
#   1. can0 UP      —— lift节点打不开CAN会fail-fast整launch退出(start_all注释)
#   2. 底盘串口     —— /dev/wheeltec_controller缺失时底盘节点无意义
#   3. 工作区已构建 —— devel/setup.bash缺失=未catkin_make
#   4. 无残留master/launch —— 2026-12-10同名节点互挤级联退出的坑
#   5. FD125只读SDO应答 —— 拒绝can0表面UP但USB传输失效的情况
LOGTAG="robot-preflight"
fail() { echo "[$LOGTAG] FAIL: $1" >&2; logger -t "$LOGTAG" "FAIL: $1"; exit 1; }
info() { echo "[$LOGTAG] $1"; logger -t "$LOGTAG" "$1"; }

# 等待类检查:最多等60s(启动早期udev/驱动可能还没就绪),逐2s探测
wait_for() { # $1=描述 $2=探测命令
  local diagnostic=""
  for i in $(seq 1 30); do
    if diagnostic=$(eval "$2" 2>&1); then info "OK: $1"; return 0; fi
    sleep 2
  done
  fail "$1 等待60s超时${diagnostic:+; 最后反馈: $diagnostic}"
}

info "=== 开机自检开始 ==="
wait_for "can0 已UP" 'ip link show can0 | grep -Eq "<([^>]*,)?UP(,|>)"'
wait_for "底盘串口(/dev/wheeltec_controller)" '[ -c /dev/wheeltec_controller ] && [ -r /dev/wheeltec_controller ] && [ -w /dev/wheeltec_controller ]'
[ -f "$HOME/wheeltec_robot/devel/setup.bash" ] || fail "工作区未构建(~/wheeltec_robot/devel/setup.bash 不存在,先 catkin_make)"
info "OK: 工作区已构建"
if pgrep -f 'rosmaster|roslaunch' >/dev/null 2>&1; then
  fail "检测到残留ROS进程(rosmaster/roslaunch),先清理旧会话再自启,防同名节点互挤"
fi
info "OK: 无残留ROS进程"
# UP 状态只说明内核网卡被启用，USB TX URB 异常时仍可能完全收不到FD125应答。
# 仅用只读SDO对象检查收发；驱动报警状态保留给正式节点诊断。
wait_for "FD125 CAN只读收发" 'python3 "$HOME/wheeltec_robot/src/kinco_lift_control/scripts/probe_drive.py" --health --interface can0 --node-id 1'
info "=== 自检全部通过 ==="
exit 0
