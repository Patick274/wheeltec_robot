#!/usr/bin/env python3
"""底盘+升降柱 单窗口键盘控制.

升降: 方向键升/降(松开0.25s自停), c确认坐标 -> 空格使能, ESC停止.
底盘: u i o / j k l / m , . 移动(差速), k停, 1/2整体调速, 平滑加减速与原turtlebot节点一致.
通用: 任意未映射键=双停(升降halt+底盘回零), q/Ctrl+C=停止并退出.
"""
import json
import math
import os
import select
import sys
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int8, String
from std_srvs.srv import SetBool, Trigger
from kinco_lift.teleop import ArrowParser

# 底盘按键(差速); 与升降安全键不冲突, 冲突时ArrowParser以安全键为准
CHASSIS_KEYS = {
    b'u': ('move', 1.0, 1.0), b'i': ('move', 1.0, 0.0), b'o': ('move', 1.0, -1.0),
    b'j': ('move', 0.0, 1.0), b'l': ('move', 0.0, -1.0),
    b'm': ('move', -1.0, -1.0), b',': ('move', -1.0, 0.0), b'.': ('move', -1.0, 1.0),
    b'k': ('base_stop',),
    b'1': ('speed', 1.1), b'2': ('speed', 0.9),
}

BANNER = """
================ 底盘 + 升降柱 单窗口控制 ================
升降柱:  按住 上/下方向键 = 升/降 (松开0.25s自动停)
         c = 确认坐标(需在下限位) -> 空格 = 使能
         r = 悬空快速恢复(不用回下限位: 核验重锚+确认) -> 空格使能
         ESC = 升降停止
底盘:       u    i    o      i/, = 前进/后退   j/l = 左/右转
            j    k    l      u/o/m/. = 斜向    k = 底盘停
            m    ,    .      1/2 = 底盘速度 +/-10%
通用:    任意未映射键 = 底盘+升降 双停 | q/Ctrl+C = 停止并退出
==========================================================
"""


class CombinedKeyboard:
    def __init__(self):
        self.ns = rospy.get_param('~lift_namespace', '/lift').rstrip('/')
        self.release_timeout = float(rospy.get_param('~release_timeout_s', 0.25))
        if not math.isfinite(self.release_timeout) or not 0.1 <= self.release_timeout <= 0.3:
            raise ValueError('release_timeout_s must be 0.1..0.3 seconds.')
        # 升降状态
        self.status, self.status_time = {}, None
        self.direction, self.last_arrow, self.escape_time = 0, None, None
        # 底盘状态(初值与turtlebot_teleop_key一致)
        self.speed = float(rospy.get_param('~base_linear_speed', 0.15))
        self.turn = float(rospy.get_param('~base_angular_speed', 0.25))
        self.base_x, self.base_th, self.last_move = 0.0, 0.0, None
        self.control_speed, self.control_turn = 0.0, 0.0
        self.base_hold_s = 0.5  # 无新移动键超过0.5s底盘目标回零(依赖终端按键重复)
        self.parser = ArrowParser(extra_keys=CHASSIS_KEYS)
        # ROS接口
        self.lift_pub = rospy.Publisher(self.ns + '/keyboard_command', Int8, queue_size=1)
        self.base_pub = rospy.Publisher('/cmd_vel_teleop', Twist, queue_size=5)
        self.sub = rospy.Subscriber(self.ns + '/status', String, self.status_cb, queue_size=1)
        self.enable = rospy.ServiceProxy(self.ns + '/enable_keyboard', SetBool)
        self.confirm = rospy.ServiceProxy(self.ns + '/confirm_keyboard_coordinates', Trigger)
        self.reanchor = rospy.ServiceProxy(self.ns + '/reference_from_frame', Trigger)
        self.halt = rospy.ServiceProxy(self.ns + '/keyboard_stop', Trigger)

    # ---------- 升降(逻辑与lift_keyboard.py一致) ----------
    def status_cb(self, msg):
        try:
            state = json.loads(msg.data)
            if not isinstance(state, dict):
                return
            self.status, self.status_time = state, time.monotonic()
        except (ValueError, TypeError):
            pass

    def fresh(self):
        return self.status_time is not None and time.monotonic() - self.status_time <= 0.75

    def neutral(self):
        self.direction, self.last_arrow = 0, None
        self.lift_pub.publish(Int8(data=0))

    def publish_lift(self):
        if (not self.fresh() or self.last_arrow is None or
                time.monotonic() - self.last_arrow > self.release_timeout):
            self.direction = 0
        self.lift_pub.publish(Int8(data=self.direction))

    # ---------- 底盘 ----------
    def base_zero(self):
        self.base_x, self.base_th = 0.0, 0.0

    def publish_base(self):
        if self.last_move is None or time.monotonic() - self.last_move > self.base_hold_s:
            self.base_zero()
        target_speed = self.speed * self.base_x
        target_turn = self.turn * self.base_th
        # 本循环20Hz,步进取原turtlebot节点(10Hz)的一半,保持相同加速手感
        if target_speed > self.control_speed:
            self.control_speed = min(target_speed, self.control_speed + 0.05)
        elif target_speed < self.control_speed:
            self.control_speed = max(target_speed, self.control_speed - 0.05)
        if target_turn > self.control_turn:
            self.control_turn = min(target_turn, self.control_turn + 0.25)
        elif target_turn < self.control_turn:
            self.control_turn = max(target_turn, self.control_turn - 0.25)
        twist = Twist()
        twist.linear.x = self.control_speed
        twist.angular.z = self.control_turn
        self.base_pub.publish(twist)

    def resume_midair(self):
        """悬空快速恢复:核验重锚标定帧+确认坐标,不用回下限位."""
        try:
            anchor = self.reanchor()
            rospy.loginfo('reference_from_frame %s: %s', anchor.success, anchor.message)
            if not anchor.success and 'already confirmed' not in anchor.message:
                return
            result = self.confirm()
            rospy.loginfo('confirm %s: %s', result.success, result.message)
        except rospy.ServiceException as exc:
            rospy.logerr('Resume service failed: %s', exc)

    # ---------- 动作分发 ----------
    def action(self, action):
        if isinstance(action, tuple):
            if action[0] == 'move':
                self.base_x, self.base_th = action[1], action[2]
                self.last_move = time.monotonic()
            elif action[0] == 'base_stop':
                self.base_zero()
                self.control_speed, self.control_turn = 0.0, 0.0
                self.last_move = None
            elif action[0] == 'speed':
                self.speed = round(self.speed * action[1], 4)
                self.turn = round(self.turn * action[1], 4)
                print('base speed %.3f m/s, turn %.3f rad/s' % (self.speed, self.turn))
            return True
        if action in ('up', 'down'):
            state = self.status
            if (not self.fresh() or not state.get('enabled') or
                    state.get('control_mode') != 3 or state.get('stop_latched')):
                self.neutral()
                rospy.logwarn_throttle(2, 'No fresh enabled keyboard session. Confirm coordinates (c at lower limit / r mid-air), then press SPACE.')
                return True
            self.direction = 1 if action == 'up' else -1
            self.last_arrow = time.monotonic()
            return True
        self.neutral()  # 所有非方向动作升降先回中(与原单键盘逻辑一致)
        if action == 'quit':
            self.base_zero()
            try:
                self.halt()
            except rospy.ServiceException:
                rospy.logwarn('Stop service unavailable. Use hardware stop if needed.')
            return False
        if action in ('enable', 'confirm', 'resume'):
            if not self.fresh():
                rospy.logwarn('No fresh /lift/status; no service request sent.')
                return True
            if self.status.get('enabled'):
                rospy.logwarn('Already enabled. c is only for stationary pre-enable confirmation.')
                return True
            if action == 'resume':
                self.resume_midair()
                return True
            service = self.enable if action == 'enable' else self.confirm
            try:
                result = service(True) if action == 'enable' else service()
                rospy.loginfo('%s: %s', result.success, result.message)
            except rospy.ServiceException as exc:
                rospy.logerr('Keyboard service failed: %s', exc)
        elif action == 'stop':  # ESC/未映射键/未知转义: 双停
            self.base_zero()
            try:
                self.halt()
            except rospy.ServiceException:
                rospy.logwarn('Stop service unavailable; backend deadman must stop motion. Use hardware stop if needed.')
        return True

    def run(self):
        if os.name != 'posix' or not sys.stdin.isatty():
            raise RuntimeError('Run in a focused Linux TTY terminal window, not as a background node.')
        import termios
        import tty
        fd = sys.stdin.fileno()
        original = termios.tcgetattr(fd)
        print(BANNER)
        running = True
        try:
            tty.setcbreak(fd)
            while running and not rospy.is_shutdown():
                readable, _, _ = select.select([fd], [], [], 0.05)
                actions = []
                if readable:
                    data = os.read(fd, 64)
                    if not data:
                        break
                    actions = self.parser.feed(data)
                    self.escape_time = time.monotonic() if self.parser.pending else None
                elif self.escape_time is not None and time.monotonic() - self.escape_time > 0.05:
                    actions = self.parser.expire_escape()
                    self.escape_time = None
                for action in actions:
                    if not self.action(action):
                        running = False
                        break
                self.publish_lift()
                self.publish_base()
        finally:
            try:
                self.neutral()
                self.base_zero()
                self.publish_base()
                if self.halt.resolved_name:
                    self.halt()
            except (rospy.ROSException, rospy.ServiceException):
                pass
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, original)


if __name__ == '__main__':
    rospy.init_node('combined_keyboard', anonymous=True)
    try:
        CombinedKeyboard().run()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        pass
    except (ValueError, RuntimeError, OSError) as exc:
        rospy.logfatal('Combined keyboard controller failed: %s', exc)
        raise SystemExit(1)
