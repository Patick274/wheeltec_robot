#!/usr/bin/env python3
"""应急收回: 悬空卡死/会话锁死时直连CAN把柱子收回下限位(仿nudge_up.py, 2026-12-02事故后固化为工具).

定位: 应急工具,绕开lift节点监督(无编码器跳变检测/速度区校验/I2t监控).
     日常受监督收回请用 quick_home.launch(需start_all的lift节点+已确认坐标帧).
用法: roslaunch emergency_home.launch  (launch内只含本节点, 不含lift节点)
前提: /lift节点没在跑(start_all在跑就先Ctrl+C), 否则双主站抢SDO.
过程: 巡航1000rpm(与键盘上升同速)到减速区(默认100mm, 读keyboard_down_slow_counts),
      末段100rpm压到下限位开关, 触发即零速+撤使能, 自动退出.
      50ms轮询位置与双限位; 带卡死/超时/反向保护; 异常/Ctrl+C都在finally里清零速度.
完成后: 启动start_all, 键盘窗口 c -> 空格 恢复正常.
     注意: 收回只依赖物理限位开关; 若编码器帧已漂移(与lift.yaml的
     keyboard_lower_position_counts不符), start_all后需在下限位c确认重建坐标帧.
"""
import os
import sys
import time

source = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'src')
if os.path.isdir(source):
    sys.path.insert(0, source)
import rosnode
import rospy
from kinco_lift.canopen import SocketCan, SdoClient

RAW_PER_RPM = 17895.69  # 0x60FF原始值/rpm, 与nudge_up的RPM100_RAW=1789569一致(12-02实测验证)
ACCEL_RAW = 107374      # acceleration_raw(100), 与nudge_up一致


def wait_word(sdo, pred, label, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        w = sdo.read(0x6041, size=2)
        if pred(w):
            return w
        time.sleep(0.05)
    raise RuntimeError('statusword wait timeout: ' + label)


def main():
    rospy.init_node('emergency_home', anonymous=True)
    can_if = rospy.get_param('~can_interface', 'can0')
    node_id = int(rospy.get_param('~node_id', 1))
    cruise_rpm = float(rospy.get_param('~cruise_rpm', 1000))
    approach_rpm = float(rospy.get_param('~approach_rpm', 100))
    counts_per_rev = int(rospy.get_param('~encoder_counts_per_rev', 65536))
    mm_rev = float(rospy.get_param('~mm_per_motor_rev', 2.25))
    lower_ref = int(rospy.get_param('~keyboard_lower_position_counts', 54908))
    slow_ref = int(rospy.get_param('~keyboard_down_slow_counts', 2967309))
    if not 1 <= approach_rpm <= 100 or not approach_rpm < cruise_rpm <= 1000:
        rospy.logfatal('bad speeds: approach 1..100 and approach < cruise <= 1000')
        return 1
    counts_mm = counts_per_rev / mm_rev
    if not lower_ref < slow_ref or (slow_ref - lower_ref) / counts_mm < 20:
        rospy.logfatal('slow zone too small; check keyboard_*_counts params')
        return 1
    if '/lift' in (rosnode.get_node_names() or []):
        rospy.logfatal('/lift node is running; Ctrl+C start_all first to avoid SDO conflict.')
        return 1

    transport = SocketCan(can_if)
    sdo = SdoClient(transport, node_id)
    cruise_raw = int(round(cruise_rpm * RAW_PER_RPM))
    approach_raw = int(round(approach_rpm * RAW_PER_RPM))
    t0 = time.monotonic()
    triggered = None
    try:
        pos = sdo.read(0x6063, signed=True)
        inp = sdo.read(0x60FD)
        print('init: pos=%d inputs=0x%X (%.1fmm above lower ref)' % (pos, inp, (pos - lower_ref) / counts_mm), flush=True)
        if inp & 1:
            print('already on lower switch; nothing to do.', flush=True)
            return 0
        if inp & 2:
            print('ABORT: upper switch active, inspect wiring!', flush=True)
            return 1
        if pos <= lower_ref:
            print('ABORT: position at/below lower ref but switch not active; check wiring/sensor.', flush=True)
            return 1
        sdo.write(0x6040, 0x0006, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x21, 'ready')
        sdo.write(0x60FF, 0, size=4, signed=True)
        sdo.write(0x6060, 3, size=1, signed=True)
        sdo.write(0x6083, ACCEL_RAW, size=4)
        sdo.write(0x6040, 0x0007, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x23, 'switched-on')
        sdo.write(0x6040, 0x000F, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x27, 'enabled')
        est_mm = (pos - lower_ref) / counts_mm
        print('enabled; descending %.0fmm: %.0frpm cruise, %.0frpm below %.0fmm.'
              % (est_mm, cruise_rpm, approach_rpm, (slow_ref - lower_ref) / counts_mm), flush=True)
        timeout = est_mm / (approach_rpm * mm_rev / 60) + 90  # 全慢速耗时+余量
        sdo.write(0x60FF, -cruise_raw, size=4, signed=True)
        phase, last_pos, last_move = 1, pos, time.monotonic()
        while True:
            if time.monotonic() - t0 > timeout:
                print('SAFETY: overall timeout %.0fs, stopping.' % timeout, flush=True)
                break
            pos = sdo.read(0x6063, signed=True)
            inp = sdo.read(0x60FD)
            if inp & 1:
                triggered = pos
                print('LOWER LIMIT triggered at pos=%d' % pos, flush=True)
                break
            if inp & 2:
                print('ABORT: upper limit during descent, wiring?', flush=True)
                break
            if pos < last_pos - 100:
                last_pos, last_move = pos, time.monotonic()
            elif time.monotonic() - last_move > 5:
                print('STALL: no progress 5s pos=%d, stopping.' % pos, flush=True)
                break
            if phase == 1 and pos <= slow_ref:
                sdo.write(0x60FF, -approach_raw, size=4, signed=True)
                phase = 2
                print('final approach: %.0frpm from pos=%d' % (approach_rpm, pos), flush=True)
            time.sleep(0.05)
        sdo.write(0x60FF, 0, size=4, signed=True)
        time.sleep(0.6)
        settle = sdo.read(0x6063, signed=True)
        inp = sdo.read(0x60FD)
        print('settle=%d inputs=0x%X lower=%s elapsed=%.0fs'
              % (settle, inp, bool(inp & 1), time.monotonic() - t0), flush=True)
        sdo.write(0x6040, 0x0007, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x23, 'switched-on-2')
        sdo.write(0x6040, 0x0006, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x21, 'ready-2')
        print('disabled cleanly.', flush=True)
        return 0 if triggered is not None else 1
    finally:
        try:
            sdo.write(0x60FF, 0, size=4, signed=True)
        except Exception:
            pass
        transport.close()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
