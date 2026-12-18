#!/usr/bin/env python3
"""一键收回客户端，自动停车、停稳失能，复用正式lift节点。

复用已有底盘和lift。下限位可自动核验参考，悬空不自动重锚。中断/反馈断更尽力调用stop。
"""
import json
import threading
import time

import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from geometry_msgs.msg import Twist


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
        self.preparing = False
        self.sub = rospy.Subscriber(self.ns + '/status', String, self.status_cb, queue_size=1)
        if not self.check_only:
            self.home = rospy.ServiceProxy(self.ns + '/home_to_lower_limit', Trigger)
            self.stop = rospy.ServiceProxy(self.ns + '/stop', Trigger)
            self.halt = rospy.ServiceProxy(self.ns + '/keyboard_stop', Trigger)
            self.disable = rospy.ServiceProxy(self.ns + '/enable', SetBool)
            self.reference = rospy.ServiceProxy(self.ns + '/reference_here', Trigger)
            self.base_stop = rospy.Publisher('/cmd_vel_teleop', Twist, queue_size=1)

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

    def prepare_home(self, session_id):
        """一个启动命令完成常规准备，不伪造反馈或静默重锚悬空坐标。"""
        deadline = time.monotonic() + 8
        halted = disabled = referenced = False
        after_action = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            state, stamp = self.snapshot()
            if state.get('session_id') != session_id:
                raise RuntimeError('准备期间升降节点重启，请检查节点退出原因。')
            if state.get('recovering'):
                raise RuntimeError('已有回位任务正在执行，请勿重复启动。')
            self.base_stop.publish(Twist())
            if after_action is not None and stamp <= after_action:
                time.sleep(.05)
                continue
            if not state.get('frame_confirmed') and not state.get('lower_limit'):
                raise RuntimeError('悬空坐标未确认，无法自动收回；当前计数 {}。'
                                   '程序不会自动重锚异常计数。'.format(state.get('position_counts')))
            if state.get('enabled') or state.get('busy') or state.get('stopping'):
                if not halted:
                    self.preparing = True
                    result = self.halt()
                    if not result.success:
                        raise RuntimeError('停车请求失败：' + result.message)
                    halted = True
                    after_action = time.monotonic()
                    rospy.loginfo('正在自动停车，等待实测停稳。')
                    time.sleep(.05)
                    continue
                if state.get('busy') or state.get('stopping'):
                    time.sleep(.05)
                    continue
            if state.get('enabled') or state.get('drive_enabled'):
                if not disabled:
                    self.preparing = True
                    result = self.disable(False)
                    if not result.success:
                        raise RuntimeError('自动失能失败：' + result.message)
                    disabled = True
                    after_action = time.monotonic()
                    rospy.loginfo('正在自动失能，等待驱动器反馈。')
                time.sleep(.05)
                continue
            if not state.get('frame_confirmed'):
                if not referenced:
                    self.preparing = True
                    result = self.reference()
                    if not result.success:
                        raise RuntimeError('下限位原点核验失败：' + result.message)
                    referenced = True
                    after_action = time.monotonic()
                time.sleep(.05)
                continue
            if state.get('home_interlock'):
                time.sleep(.05)
                continue
            return state
        raise RuntimeError('自动准备未完成：请松开遥控器和键盘，核对实时停车反馈。')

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
            if self.check_only:
                self.check_ready(state)
                if any(state.get(k) is None for k in ('drive_enabled', 'home_interlock', 'velocity_rpm', 'session_id')):
                    raise RuntimeError('状态字段不全，请核对 lift_node 版本。')
                banner(True, '只读预检未发现阻断项。未发出收回指令，仍需现场核实坐标和限位。')
                return 0
            session_id = state.get('session_id')
            state = self.prepare_home(session_id)
            attempted = True
            result = self.home()
            if not result.success:
                attempted = False
                self.preparing = False
                rospy.logerr('Home rejected: %s', result.message)
                banner(False, '收回请求被拒绝: ' + result.message)
                return 1
            rospy.loginfo('Home accepted; waiting for fresh lower-limit and standstill feedback.')
            # 服务调用期间仍可能收到旧的空闲帧，等待应答后的下一份反馈。
            started = time.monotonic()
            entered_recovery = False
            while not rospy.is_shutdown() and time.monotonic() - started < 1810:
                state, stamp = self.snapshot()
                self.base_stop.publish(Twist())
                if stamp > started:
                    if state.get('session_id') != session_id:
                        raise RuntimeError('升降节点会话变更或坐标确认丢失，无法确认回位。')
                    if state.get('frame_confirmed') is not True:
                        if entered_recovery or time.monotonic() - started >= 5:
                            raise RuntimeError('坐标确认丢失，无法确认回位。')
                        time.sleep(0.05)
                        continue
                    if (state.get('busy') is False and state.get('enabled') is False
                            and not state.get('drive_enabled')
                            and state.get('lower_limit') is True and not state.get('recovering')
                            and not state.get('stopping')):
                        complete = True
                        rospy.loginfo('Home complete: lower limit active, stopped and disabled.')
                        banner(True, '已回位: 新鲜反馈确认下限位有效、停稳且撤使能。')
                        return 0
                    if state.get('recovering'):
                        entered_recovery = True
                    elif not entered_recovery and time.monotonic() - started < 5:
                        # ROS反馈与服务回执不同步，允许等待启动帧，故障/失联仍立即处理。
                        time.sleep(0.05)
                        continue
                    else:
                        raise RuntimeError('Home interrupted or did not enter recovery; inspect /lift/status.')
                time.sleep(0.05)
            raise RuntimeError('Home client shutdown/timeout; requesting stop.')
        except (rospy.ROSException, rospy.ServiceException, RuntimeError, ValueError) as exc:
            rospy.logerr('Home failed: %s', exc)
            banner(False, '收回未完成: ' + str(exc))
            return 1
        finally:
            if (attempted or self.preparing) and not complete:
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
