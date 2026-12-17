#!/usr/bin/env python3
"""收回客户端:只调用正式lift节点,不打开CAN、不自动复位或确认坐标.

先运行底盘+lift且关闭键盘客户端,人工核实保留帧。客户端中断/反馈断更尽力调用stop。
"""
import json
import threading
import time

import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def banner(ok, message):
    color, mark = ('\033[1;32m', '✓') if ok else ('\033[1;31m', '✗')
    print('\n' + color + '=' * 52 + '\n  ' + mark + ' ' + message + '\n'
          + '=' * 52 + '\033[0m\n', flush=True)


class HomeClient:
    def __init__(self):
        self.ns = rospy.get_param('~lift_namespace', '/lift').rstrip('/')
        self.check_only = rospy.get_param('~check_only', False) is not False
        self.lock = threading.Lock()
        self.status, self.status_time = {}, None
        self.status_count = 0
        self.sub = rospy.Subscriber(self.ns + '/status', String, self.status_cb, queue_size=1)
        if not self.check_only:
            self.home = rospy.ServiceProxy(self.ns + '/home_to_lower_limit', Trigger)
            self.stop = rospy.ServiceProxy(self.ns + '/stop', Trigger)

    def status_cb(self, msg):
        try:
            state = json.loads(msg.data)
            if not isinstance(state, dict):
                return
            with self.lock:
                self.status, self.status_time = state, time.monotonic()
                self.status_count += 1
        except (ValueError, TypeError):
            pass

    def snapshot(self):
        with self.lock:
            if self.status_time is None or time.monotonic() - self.status_time > 0.75:
                raise RuntimeError('No fresh /lift/status; inspect the running lift node.')
            state, stamp = dict(self.status), self.status_time
        if (not state.get('connected') or state.get('error_status') or
                state.get('error_status2') or state.get('stop_latched') or state.get('upper_limit')):
            raise RuntimeError('Lift feedback reports a fault, stop latch or upper limit.')
        return state, stamp

    @staticmethod
    def check_ready(state):
        reasons = []
        if state.get('motion_allowed') is False:
            reasons.append('配置未开放运动 (motion_allowed)')
        if state.get('home_interlock'):
            reasons.append('底盘停车条件未满足 (home_interlock) ' + str(state['home_interlock']))
        rpm = state.get('velocity_rpm')
        if rpm is not None and (type(rpm) not in (int, float) or not abs(rpm) <= 1):
            reasons.append('反馈转速未满足停稳要求 (velocity_rpm)')
        if state.get('enabled') is not False or state.get('drive_enabled'):
            reasons.append('升降仍使能或状态未知 (enabled/drive_enabled)')
        if state.get('busy') is not False or state.get('stopping') or state.get('recovering'):
            reasons.append('轴未空闲或仍在停止 (busy/stopping/recovering)')
        if state.get('frame_confirmed') is not True:
            reasons.append('本会话坐标未确认 (frame_confirmed)，当前计数 {}，启动计数 {}。'
                           '请先独立核对物理位置和原点，禁止自动重锚'.format(
                               state.get('position_counts'), state.get('startup_counts', '未知')))
        if reasons:
            raise RuntimeError('，'.join(reasons))

    def run(self):
        attempted = complete = False
        try:
            if not self.check_only:
                rospy.wait_for_service(self.ns + '/home_to_lower_limit', timeout=3)
            deadline = time.monotonic() + 3
            # /lift/status 是锁存话题。须看到后续帧，不能凭缓存判断。
            while self.status_count < 2 and not rospy.is_shutdown() and time.monotonic() < deadline:
                time.sleep(0.05)
            if rospy.is_shutdown():
                return 1
            if self.status_count < 2:
                raise RuntimeError('未收到持续更新的 /lift/status，请检查升降节点。')
            state, _ = self.snapshot()
            self.check_ready(state)
            if self.check_only:
                if any(state.get(k) is None for k in ('drive_enabled', 'home_interlock', 'velocity_rpm', 'session_id')):
                    raise RuntimeError('状态字段不全，请核对 lift_node 版本。')
                banner(True, '只读预检未发现阻断项。未发出收回指令，仍需现场核实坐标和限位。')
                return 0
            session_id = state.get('session_id')
            attempted = True
            result = self.home()
            if not result.success:
                attempted = False
                rospy.logerr('Home rejected: %s', result.message)
                banner(False, '收回请求被拒绝: ' + result.message)
                return 1
            rospy.loginfo('Home accepted; waiting for fresh lower-limit and standstill feedback.')
            # 服务调用期间仍可能收到旧的空闲帧，等待应答后的下一份反馈。
            started = time.monotonic()
            while not rospy.is_shutdown() and time.monotonic() - started < 1810:
                state, stamp = self.snapshot()
                if stamp > started:
                    if state.get('session_id') != session_id or state.get('frame_confirmed') is not True:
                        raise RuntimeError('升降节点会话变更或坐标确认丢失，无法确认回位。')
                    if (state.get('busy') is False and state.get('enabled') is False
                            and not state.get('drive_enabled')
                            and state.get('lower_limit') is True and not state.get('recovering')
                            and not state.get('stopping')):
                        complete = True
                        rospy.loginfo('Home complete: lower limit active, stopped and disabled.')
                        banner(True, '已回位: 新鲜反馈确认下限位有效、停稳且撤使能。')
                        return 0
                    if not state.get('recovering'):
                        raise RuntimeError('Home interrupted or did not enter recovery; inspect /lift/status.')
                time.sleep(0.05)
            raise RuntimeError('Home client shutdown/timeout; requesting stop.')
        except (rospy.ROSException, rospy.ServiceException, RuntimeError, ValueError) as exc:
            rospy.logerr('Home failed: %s', exc)
            banner(False, '收回未完成: ' + str(exc))
            return 1
        finally:
            if attempted and not complete:
                try:
                    result = self.stop()
                    if not result.success:
                        rospy.logerr('Stop rejected; verify standstill and use physical stop if needed.')
                except (rospy.ROSException, rospy.ServiceException):
                    rospy.logerr('Stop service unavailable; inspect drive supervision/physical stop.')


if __name__ == '__main__':
    rospy.init_node('quick_home', anonymous=True)
    try:
        raise SystemExit(HomeClient().run())
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        raise SystemExit(130)
