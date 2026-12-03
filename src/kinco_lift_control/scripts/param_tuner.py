#!/usr/bin/env python3
"""升降柱+底盘 一屏调参TUI.

升降速度区以"距限位的mm距离"表示降速点(内部存绝对编码器计数);
s保存时先调/lift/update_speed_zones热更新(静止未使能才接受),
成功后set_param+写回lift.yaml与base_speeds.yaml持久化.
1-7选择 Enter确认 Esc放弃 | s保存 r重读 q退出.
"""
import json
import math
import os
import select
import sys
import time
from datetime import datetime

import rospy
from std_msgs.msg import String
from kinco_lift_control.srv import UpdateSpeedZones
from kinco_lift.teleop import SpeedZones


class ParamTuner:
    LIFT_NS = '/lift'
    BASE_NS = '/combined_keyboard'

    def __init__(self):
        self.status, self.status_time = {}, None
        self.msg = ''
        self.dirty = False
        self.redraw = True
        self.sub = rospy.Subscriber(self.LIFT_NS + '/status', String, self.status_cb, queue_size=1)
        self.update_srv = rospy.ServiceProxy(self.LIFT_NS + '/update_speed_zones', UpdateSpeedZones)
        self.reload()

    # ---------- 参数读取与换算 ----------
    def reload(self):
        g = lambda key: rospy.get_param(self.LIFT_NS + '/' + key)
        missing = [k for k in ('keyboard_cruise_rpm', 'keyboard_approach_rpm',
                               'keyboard_up_slow_counts', 'keyboard_down_slow_counts',
                               'keyboard_stop_margin_mm', 'keyboard_lower_position_counts',
                               'keyboard_upper_position_counts', 'encoder_counts_per_rev',
                               'mm_per_motor_rev') if not rospy.has_param(self.LIFT_NS + '/' + k)]
        if missing:
            raise RuntimeError('Lift params missing on server: %s. Start lift.launch first.' % ','.join(missing))
        self.fast = float(g('keyboard_cruise_rpm'))
        self.slow = float(g('keyboard_approach_rpm'))
        self.up_slow = int(g('keyboard_up_slow_counts'))
        self.down_slow = int(g('keyboard_down_slow_counts'))
        self.margin = float(g('keyboard_stop_margin_mm'))
        self.lower = int(g('keyboard_lower_position_counts'))
        self.upper = int(g('keyboard_upper_position_counts'))
        self.counts = float(g('encoder_counts_per_rev'))
        self.mm_rev = float(g('mm_per_motor_rev'))
        self.direction = int(rospy.get_param(self.LIFT_NS + '/up_direction', 1))
        self.max_rpm = float(rospy.get_param(self.LIFT_NS + '/max_motor_rpm', 1000.0))
        self.max_speed = float(rospy.get_param(self.LIFT_NS + '/max_speed_mm_s', 37.5))
        self.base_linear = float(rospy.get_param(self.BASE_NS + '/base_linear_speed', 0.15))
        self.base_angular = float(rospy.get_param(self.BASE_NS + '/base_angular_speed', 0.25))
        self.dirty = False
        self.redraw = True

    def mm_per_count(self):
        return self.mm_rev / self.counts

    def up_mm(self):
        return (self.upper - self.up_slow) * self.mm_per_count()

    def down_mm(self):
        return (self.down_slow - self.lower) * self.mm_per_count()

    def status_cb(self, msg):
        try:
            state = json.loads(msg.data)
            if isinstance(state, dict):
                self.status, self.status_time = state, time.monotonic()
                self.redraw = True
        except (ValueError, TypeError):
            pass

    def fresh(self):
        return self.status_time is not None and time.monotonic() - self.status_time <= 0.75

    def lock_reason(self):
        if not self.fresh():
            return None
        s = self.status
        for key in ('enabled', 'busy', 'stop_latched', 'recovering'):
            if s.get(key):
                return key
        if s.get('upper_escape_phase'):
            return 'upper_escape'
        return None

    # ---------- 界面 ----------
    def items(self):
        return [
            ('升/降 快速度', self.fast, 'rpm'),
            ('升/降 慢速度', self.slow, 'rpm'),
            ('上行降速点距上限位', self.up_mm(), 'mm'),
            ('下行降速点距下限位', self.down_mm(), 'mm'),
            ('停止余量 margin', self.margin, 'mm'),
            ('底盘线速度', self.base_linear, 'm/s'),
            ('底盘角速度', self.base_angular, 'rad/s'),
        ]

    def draw(self):
        lines = ['\033[H']
        def row(text=''):
            lines.append('\033[2K' + text + '\n')
        row('============ 升降柱 + 底盘 参数调整 ============')
        lock = self.lock_reason()
        if self.fresh():
            s = self.status
            rpm = s.get('velocity_raw', 0) * 1875.0 / (512.0 * self.counts) if self.counts else 0
            row('状态: enabled=%s busy=%s vel=%.1frpm  %s' %
                (s.get('enabled'), s.get('busy'), rpm,
                 ('[锁定:%s]' % lock) if lock else '[可编辑]'))
            row('位置: %d counts (%s mm)' % (s.get('position_counts', 0),
                '%.1f' % s['position_mm'] if s.get('position_mm') is not None else '?'))
        else:
            row('状态: 无/lift/status(服务端仍会校验)  %s' % ('[锁定]' if lock else ''))
            row('')
        row('')
        for i, (label, value, unit) in enumerate(self.items()):
            extra = ''
            if i == 2:
                extra = '  (up_slow=%d)' % self.up_slow
            elif i == 3:
                extra = '  (down_slow=%d)' % self.down_slow
            row('[%d] %-18s %10.4g %-5s%s%s' % (i + 1, label, value, unit, extra,
                                                ' *' if self.dirty else ''))
        row('')
        row('------------------------------------------------')
        row('1-7选择  Enter确认  Esc放弃 | s保存  r重读  q退出')
        row(('消息: ' + self.msg) if self.msg else '')
        sys.stdout.write(''.join(lines) + '\033[J')
        sys.stdout.flush()

    def prompt(self, text):
        sys.stdout.write('\r\033[2K%s' % text)
        sys.stdout.flush()

    def edit(self, fd, idx):
        label, value, unit = self.items()[idx]
        buf = ''
        self.prompt('输入新值 [%d] %s (当前 %.4g %s, Enter确认/Esc放弃): ' % (idx + 1, label, value, unit))
        while True:
            ch = os.read(fd, 1)
            if not ch:
                return None
            if ch in (b'\r', b'\n'):
                break
            if ch == b'\x1b':
                self.msg = '已放弃修改 [%d]' % (idx + 1)
                return None
            if ch in (b'\x7f', b'\x08'):
                buf = buf[:-1]
            elif ch in b'0123456789.-':
                buf += ch.decode()
            self.prompt('输入新值 [%d] %s: %s' % (idx + 1, label, buf))
        if not buf or buf in ('-', '.', '-.'):
            self.msg = '[%d] 未输入数值,未修改' % (idx + 1)
            return None
        try:
            val = float(buf)
        except ValueError:
            self.msg = '[%d] 输入%s不是数值' % (idx + 1, buf)
            return None
        if not math.isfinite(val) or val <= 0:
            self.msg = '[%d] 必须是正数' % (idx + 1)
            return None
        return val

    def apply_edit(self, idx, val):
        if idx == 0:
            if val > self.max_rpm or val * self.mm_rev / 60 > self.max_speed:
                self.msg = '快速度不能超过上限 %.4g rpm (%.4g mm/s)' % (self.max_rpm, self.max_speed)
                return
            self.fast = val
        elif idx == 1:
            self.slow = val
        elif idx == 2:
            self.up_slow = int(self.upper - round(val / self.mm_per_count()))
        elif idx == 3:
            self.down_slow = int(self.lower + round(val / self.mm_per_count()))
        elif idx == 4:
            self.margin = val
        elif idx == 5:
            self.base_linear = val
        else:
            self.base_angular = val
        self.dirty = True
        self.msg = '[%d] 已改为 %.4g(未保存,按s生效)' % (idx + 1, val)

    # ---------- 校验与保存 ----------
    def build_zones(self):
        params = {
            'keyboard_lower_position_counts': self.lower,
            'keyboard_upper_position_counts': self.upper,
            'keyboard_down_slow_counts': self.down_slow,
            'keyboard_up_slow_counts': self.up_slow,
            'keyboard_cruise_rpm': self.fast,
            'keyboard_approach_rpm': self.slow,
            'keyboard_stop_margin_mm': self.margin,
        }
        return SpeedZones(params, self.counts, self.mm_rev, self.direction)

    def check(self):
        try:
            zones = self.build_zones()
        except (ValueError, OverflowError) as exc:
            return '本地校验失败: %s' % exc
        if zones.fast > self.max_rpm or zones.fast * self.mm_rev / 60 > self.max_speed:
            return '快速度超过上限 %.4g rpm (%.4g mm/s)' % (self.max_rpm, self.max_speed)
        return None

    def save(self):
        err = self.check()
        if err:
            self.msg = err
            return
        lock = self.lock_reason()
        if lock:
            self.msg = '升降柱处于%s状态,禁止修改速度区;先停止并取消使能.' % lock
            return
        try:
            resp = self.update_srv(self.fast, self.slow, self.up_slow, self.down_slow, self.margin)
        except rospy.ServiceException as exc:
            self.msg = 'update_speed_zones服务不可用: %s' % exc
            return
        if not resp.success:
            self.msg = '服务端拒绝: %s' % resp.message
            return
        try:
            self.persist()
        except (OSError, ValueError, rospy.ROSException) as exc:
            self.msg = '热更新已生效,但持久化失败(重启将还原旧值): %s' % exc
            return
        self.dirty = False
        self.msg = '已热更新并持久化(%s)' % datetime.now().strftime('%H:%M:%S')

    def persist(self):
        """升降由服务端写回lift.yaml;底盘set_param后combined_keyboard自动写base_speeds.yaml."""
        rospy.set_param(self.BASE_NS + '/base_linear_speed', self.base_linear)
        rospy.set_param(self.BASE_NS + '/base_angular_speed', self.base_angular)

    # ---------- 主循环 ----------
    def run(self):
        if os.name != 'posix' or not sys.stdin.isatty():
            raise RuntimeError('Run in a focused Linux TTY terminal window.')
        import termios
        import tty
        fd = sys.stdin.fileno()
        original = termios.tcgetattr(fd)
        sys.stdout.write('\033[2J')
        running = True
        try:
            tty.setcbreak(fd)
            last_draw = 0.0
            while running and not rospy.is_shutdown():
                readable, _, _ = select.select([fd], [], [], 0.05)
                if readable:
                    ch = os.read(fd, 1)
                    if not ch:
                        break
                    running = self.handle_key(fd, ch)
                if self.redraw or time.monotonic() - last_draw > 0.5:
                    self.draw()
                    last_draw = time.monotonic()
                    self.redraw = False
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, original)
            sys.stdout.write('\033[2J\033[H')
            sys.stdout.flush()

    def handle_key(self, fd, ch):
        if ch in (b'q', b'\x03'):
            return False
        if ch == b's':
            self.save()
        elif ch == b'r':
            try:
                self.reload()
                self.msg = '已从参数服务器重读.'
            except RuntimeError as exc:
                self.msg = str(exc)
        elif ch in b'1234567':
            idx = int(ch) - 1
            val = self.edit(fd, idx)
            if val is not None:
                self.apply_edit(idx, val)
        self.redraw = True
        return True


if __name__ == '__main__':
    rospy.init_node('param_tuner')
    try:
        ParamTuner().run()
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        pass
    except (RuntimeError, ValueError, OSError) as exc:
        rospy.logfatal('Param tuner failed: %s', exc)
        raise SystemExit(1)
