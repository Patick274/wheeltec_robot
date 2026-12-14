#!/usr/bin/env python3
"""直连 CAN 应急收回。只允许在标定帧可信、底盘停稳、无其他控制端时使用。

保留独立入口，不具有 /lift 全部监督功能。常规收回使用 quick_home。
拒绝位置与开关矛盾、上限位、反向或运动授权缺失。异常退出仅能尽力请求停车。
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
from kinco_lift.controller import LiftConfig, LiftError


def wait_word(sdo, pred, label, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if rospy.is_shutdown():
            raise InterruptedError('shutdown during ' + label)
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
    params = rospy.get_param('~', {})
    try:
        cfg = LiftConfig(params)
        cfg.validate_motion()
    except (LiftError, ValueError, TypeError) as exc:
        rospy.logfatal('Invalid recovery configuration: %s', exc)
        return 1
    if (rospy.is_shutdown() or params.get('simulate') or not cfg.zones or
            not all(k in params for k in ('keyboard_lower_position_counts',
                                          'keyboard_upper_position_counts',
                                          'keyboard_down_slow_counts'))):
        rospy.logfatal('Direct recovery needs a live, calibrated physical profile.')
        return 1
    if not (1 <= approach_rpm <= min(100, cfg.zones.slow) and
            approach_rpm < cruise_rpm <= min(1000, cfg.max_rpm, cfg.zones.fast)):
        rospy.logfatal('Recovery speeds exceed configured limits or are out of order.')
        return 1
    counts_mm = cfg.counts / cfg.mm_rev
    lower_ref = cfg.zones.lower
    tolerance = cfg.coordinate_tolerance * counts_mm
    slow_ref = cfg.home_slow_boundary(cruise_rpm)
    if (cfg.zones.down_switch - lower_ref) / counts_mm < 20:
        rospy.logfatal('Slow zone too small.')
        return 1
    if '/lift' in rosnode.get_node_names():
        rospy.logfatal('/lift already running; refusing concurrent CAN control.')
        return 1

    transport = SocketCan(can_if, exclusive_node=node_id)
    took_control = False
    try:
        sdo = SdoClient(transport, node_id)
        pos = sdo.read(0x6063, signed=True)
        inp = sdo.read(0x60FD)
        if (inp & 2 or pos > cfg.zones.upper + tolerance or
                abs(sdo.read(0x606C, signed=True)) > cfg.velocity_raw(1)):
            rospy.logerr('Upper limit active, invalid position or axis moving.')
            return 1
        if inp & 1:
            return 0 if abs(pos - lower_ref) <= tolerance else 1
        if pos <= lower_ref or rospy.is_shutdown():
            rospy.logerr('Shutdown or lower reference reached without limit.')
            return 1

        took_control = True
        sdo.write(0x6040, 0x0006, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x21, 'ready')
        sdo.write(0x60FF, 0, size=4, signed=True)
        sdo.write(0x6060, 3, size=1, signed=True)
        sdo.write(0x6083, cfg.acceleration_raw(cfg.accel), size=4)
        sdo.write(0x6040, 0x0007, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x23, 'switched-on')
        sdo.write(0x6040, 0x000F, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x27, 'enabled')

        last_move = time.monotonic()
        deadline = last_move + (pos - lower_ref) / counts_mm / (approach_rpm * cfg.mm_rev / 60) + 90
        lowest = last_pos = pos
        previous, previous_at = pos, last_move
        triggered = False
        rpm = None
        # 使能后先复读位置和开关，已在减速区就从慢速开始。
        while not rospy.is_shutdown():
            pos = sdo.read(0x6063, signed=True)
            inp = sdo.read(0x60FD)
            now = time.monotonic()
            allowed = cfg.max_speed * (now - previous_at) * 2 + cfg.coordinate_tolerance
            if abs(pos - previous) > allowed * counts_mm:
                rospy.logerr('Encoder jump during recovery.')
                break
            previous, previous_at = pos, now
            if (inp & 2 or pos > lowest + cfg.tolerance * counts_mm or now > deadline):
                rospy.logerr('Upper limit, reverse travel or recovery timeout.')
                break
            lowest = min(lowest, pos)
            if inp & 1:
                triggered = abs(pos - lower_ref) <= tolerance
                break
            if pos < lower_ref - tolerance or sdo.read(0x6061, size=1, signed=True) != 3:
                rospy.logerr('Lower limit missing or velocity mode lost.')
                break
            if pos < last_pos - 100:
                last_pos, last_move = pos, now
            elif now - last_move > 5:
                rospy.logerr('No downward progress for 5 seconds.')
                break
            target = approach_rpm if pos <= slow_ref or rpm == approach_rpm else cruise_rpm
            if rospy.is_shutdown():
                break
            if rpm != target:
                rpm = target
                sdo.write(0x60FF, -cfg.velocity_raw(rpm), size=4, signed=True)
            time.sleep(0.05)

        sdo.write(0x60FF, 0, size=4, signed=True)
        if rospy.is_shutdown():
            return 1
        time.sleep(0.6)
        settled = sdo.read(0x6063, signed=True)
        inputs = sdo.read(0x60FD)
        stopped = abs(sdo.read(0x606C, signed=True)) <= cfg.velocity_raw(1)
        if not stopped:
            rospy.logerr('Standstill not confirmed.')
            return 1
        sdo.write(0x6040, 0x0007, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x23, 'switched-on-2')
        sdo.write(0x6040, 0x0006, size=2)
        wait_word(sdo, lambda w: w & 0x6F == 0x21, 'ready-2')
        took_control = False
        # 撤使能后再次核对，不能沿用减速结束时的开关状态。
        final = sdo.read(0x6063, signed=True)
        final_inputs = sdo.read(0x60FD)
        final_speed = sdo.read(0x606C, signed=True)
        if (not triggered or (inputs & 3) != 1 or abs(settled - lower_ref) > tolerance
                or (final_inputs & 3) != 1 or abs(final - lower_ref) > tolerance
                or abs(final_speed) > cfg.velocity_raw(1) or rospy.is_shutdown()):
            rospy.logerr('Lower switch and reference not confirmed at standstill.')
            return 1
        return 0
    finally:
        try:
            if took_control:
                rospy.logerr('Unconfirmed recovery stop; verify actual standstill.')
                try:
                    sdo.write(0x60FF, 0, size=4, signed=True)
                    sdo.write(0x6040, 0x0006, size=2)
                except Exception:
                    sdo.halt_unconfirmed()
        finally:
            transport.close()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
