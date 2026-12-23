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
        self.stage = '连接升降服务'
        self.home_id = None
        self.sub = rospy.Subscriber(self.ns + '/status', String, self.status_cb, queue_size=1)
        if not self.check_only:
            self.home = rospy.ServiceProxy(self.ns + '/home_to_lower_limit', Trigger)
            self.stop = rospy.ServiceProxy(self.ns + '/stop', Trigger)
            self.halt = rospy.ServiceProxy(self.ns + '/keyboard_stop', Trigger)
            self.disable = rospy.ServiceProxy(self.ns + '/enable', SetBool)
            self.reference = rospy.ServiceProxy(self.ns + '/reference_here', Trigger)
            self.acknowledge = rospy.ServiceProxy(self.ns + '/acknowledge_home_stop', Trigger)
            self.acknowledge_can = rospy.ServiceProxy(self.ns + '/acknowledge_can_reconnect', Trigger)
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

    def detail(self):
        with self.lock:
            state = dict(self.status)
        return ' '.join('{}={}'.format(k, state[k]) for k in (
            'session_id', 'position_counts', 'reference_counts', 'velocity_rpm',
            'lower_limit', 'upper_limit', 'drive_enabled', 'error_status', 'error_status2',
            'home_interlock', 'message') if k in state and state[k] != '')

    def snapshot(self, allow_retry=False):
        with self.lock:
            if self.status_time is None or time.monotonic() - self.status_time > 0.75:
                raise RuntimeError('No fresh /lift/status; inspect the running lift node.')
            state, stamp = dict(self.status), self.status_time
        if state.get('connected') is False:
            raise RuntimeError('驱动通信中断或 CAN 会话失效：' + str(state.get('last_can_error') or state.get('message', '')))
        flags = ('connected', 'stop_latched', 'upper_limit', 'lower_limit', 'enabled', 'busy',
                 'drive_enabled', 'recovering', 'stopping', 'frame_confirmed', 'motion_allowed')
        missing = [k for k in flags if type(state.get(k)) is not bool]
        missing.extend(k for k in ('error_status', 'error_status2') if type(state.get(k)) is not int)
        if not state.get('session_id') or not isinstance(state.get('home_interlock'), str):
            missing.append('session_id/home_interlock')
        rpm = state.get('velocity_rpm')
        if type(rpm) not in (float, int) or not abs(rpm) < float('inf'):
            missing.append('velocity_rpm')
        if missing:
            raise RuntimeError('反馈字段缺失或无效 ' + ', '.join(missing))
        if not state['connected']:
            raise RuntimeError('驱动通信中断或 CAN 会话失效')
        if state['error_status'] or state['error_status2'] or state.get('emcy'):
            raise RuntimeError('驱动故障 0x{:04X}/0x{:04X} EMCY={}'.format(
                state['error_status'], state['error_status2'], state.get('emcy')))
        retryable = (state.get('home_retryable') is True or
                     (state.get('can_reconnect_pending') is True and state['lower_limit']))
        if ((state['stop_latched'] and not (allow_retry and retryable))
                or state['upper_limit'] or state.get('upper_escape_phase')):
            raise RuntimeError('停止锁存' if state['stop_latched'] else '上限位有效或正在脱离上限位')
        if not state['motion_allowed']:
            raise RuntimeError('运动许可关闭')
        return state, stamp

    @staticmethod
    def check_ready(state):
        reasons = []
        if state.get('motion_allowed') is False:
            reasons.append('配置未开放运动 (motion_allowed)')
        if state.get('home_interlock'):
            reasons.append('底盘停车条件未满足 (home_interlock) ' + str(state['home_interlock']))
        if state.get('manual_input_recent'):
            reasons.append('仍有手动指令或停车补发')
        rpm = state.get('velocity_rpm')
        if rpm is not None and (type(rpm) not in (int, float) or not abs(rpm) <= 1):
            reasons.append('反馈转速未满足停稳要求 (velocity_rpm)')
        if state.get('enabled') is not False or state.get('drive_enabled'):
            reasons.append('升降仍使能或状态未知 (enabled/drive_enabled)')
        if state.get('busy') is not False or state.get('stopping') or state.get('recovering'):
            reasons.append('轴未空闲或仍在停止 (busy/stopping/recovering)')
        if state.get('frame_confirmed') is not True:
            reasons.append('本会话坐标未确认 (frame_confirmed)，当前计数 {}，启动计数 {}。'
                           '缺少可信参考，禁止用悬空读数建立原点'.format(
                               state.get('position_counts'), state.get('startup_counts', '未知')))
        if reasons:
            raise RuntimeError('，'.join(reasons))

    def prepare_home(self, session_id):
        """一个启动命令完成常规准备，不伪造反馈或静默重锚悬空坐标。"""
        deadline = time.monotonic() + 8
        halted = disabled = referenced = acknowledged = False
        after_action = None
        self.stage = '核验会话与坐标'
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            state, stamp = self.snapshot(allow_retry=True)
            if state.get('session_id') != session_id:
                raise RuntimeError('准备期间升降节点重启，请检查节点退出原因。')
            if state.get('recovering'):
                raise RuntimeError('已有回位任务正在执行，请勿重复启动。')
            self.base_stop.publish(Twist())
            if after_action is not None and stamp <= after_action:
                time.sleep(.05)
                continue
            if not state['frame_confirmed'] and not state['lower_limit']:
                raise RuntimeError('下限位未触发且本会话无可信参考，无法验证悬空计数。')
            if state['stop_latched']:
                can_recovered = state.get('can_reconnect_pending') is True
                self.stage = '核验CAN复联与下限位' if can_recovered else '核验上次回位监督停止'
                if (state['busy'] or state['stopping'] or state['enabled'] or state['drive_enabled']
                        or abs(state['velocity_rpm']) > 1 or state['home_interlock']
                        or state.get('manual_input_recent')):
                    time.sleep(.05)
                    continue
                if not acknowledged:
                    result = self.acknowledge_can() if can_recovered else self.acknowledge()
                    if not result.success:
                        raise RuntimeError('回位监督停止核验失败：' + result.message)
                    acknowledged = True
                    after_action = time.monotonic()
                time.sleep(.05)
                continue
            if state.get('enabled') or state.get('busy') or state.get('stopping'):
                self.stage = '停止旧指令并等待停稳'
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
                if state['busy'] or state['stopping'] or abs(state['velocity_rpm']) > 1:
                    time.sleep(.05)
                    continue
            if abs(state['velocity_rpm']) > 1:
                self.stage = '等待实测转速降至 1 rpm 以内'
                time.sleep(.05)
                continue
            if state.get('enabled') or state.get('drive_enabled'):
                self.stage = '失能并等待驱动反馈'
                if not state['enabled']:
                    raise RuntimeError('驱动仍使能但本节点未持有控制权')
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
            if state['home_interlock'] or state.get('manual_input_recent'):
                self.stage = '等待底盘静止' if state['home_interlock'] else '等待手动指令停止补发'
                time.sleep(.05)
                continue
            if not state['frame_confirmed']:
                self.stage = '核验下限位物理参考'
                if not referenced:
                    self.preparing = True
                    result = self.reference()
                    if not result.success:
                        raise RuntimeError('下限位原点核验失败：' + result.message)
                    referenced = True
                    after_action = time.monotonic()
                time.sleep(.05)
                continue
            self.stage = '复核回位条件'
            self.check_ready(state)
            return state
        raise RuntimeError('自动准备超时或节点退出，未启动下降')

    def run(self):
        attempted = complete = False
        try:
            if not self.check_only:
                rospy.wait_for_service(self.ns + '/home_to_lower_limit', timeout=3)
            self.stage = '读取连续反馈'
            deadline = time.monotonic() + 3
            # /lift/status 是锁存话题。须看到后续帧，不能凭缓存判断。
            while self.status_count < 2 and not rospy.is_shutdown() and time.monotonic() < deadline:
                time.sleep(0.05)
            if rospy.is_shutdown():
                return 1
            if self.status_count < 2:
                raise RuntimeError('未收到持续更新的 /lift/status，请检查升降节点。')
            state, _ = self.snapshot(allow_retry=not self.check_only)
            if self.check_only:
                self.check_ready(state)
                banner(True, '只读预检未发现阻断项。未发出收回指令，仍需现场核实坐标和限位。')
                return 0
            session_id = state.get('session_id')
            state = self.prepare_home(session_id)
            self.stage = '请求受监督回位'
            attempted = True
            result = self.home()
            if not result.success:
                attempted = False
                self.preparing = False
                rospy.logerr('Home rejected: %s', result.message)
                banner(False, '收回请求被拒绝 · ' + result.message)
                return 1
            if result.message.startswith('home_id='):
                self.home_id = result.message.split()[0].split('=', 1)[1]
            self.stage = '等待下限位、停稳和失能反馈'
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
                    if self.home_id and state.get('interrupted_home_id') == self.home_id:
                        # RB 接管已由后端执行停车，旧客户端不得再锁存新手动会话。
                        attempted = self.preparing = False
                        raise RuntimeError('本次回位已被 RB 中断，手动接管结果见手柄反馈')
                    if self.home_id and state.get('home_id') != self.home_id:
                        if not entered_recovery and time.monotonic() - started < 5:
                            time.sleep(.05)
                            continue
                        raise RuntimeError('回位任务编号不匹配')
                    if state.get('frame_confirmed') is not True:
                        if entered_recovery or time.monotonic() - started >= 5:
                            raise RuntimeError('坐标确认丢失，无法确认回位。')
                        time.sleep(0.05)
                        continue
                    if (state.get('busy') is False and state.get('enabled') is False
                            and not state.get('drive_enabled')
                            and state.get('lower_limit') is True and not state.get('recovering')
                            and not state['stopping'] and abs(state['velocity_rpm']) <= 1):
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
                        raise RuntimeError('回位状态提前消失' if entered_recovery else '5 秒内未收到回位启动反馈')
                time.sleep(0.05)
            raise RuntimeError('Home client shutdown/timeout; requesting stop.')
        except (rospy.ROSException, rospy.ServiceException, RuntimeError, ValueError) as exc:
            reason = '{} | {} | {}'.format(self.stage, exc, self.detail())
            rospy.logerr('Home failed: %s', reason)
            banner(False, '收回未完成 · ' + reason)
            return 1
        finally:
            if (attempted or self.preparing) and not complete:
                # 后端已确认软件监督停车时保留恢复语义。普通故障、断流仍请求停止。
                with self.lock:
                    stopped_by_supervisor = (self.home_id and self.status.get('home_id') == self.home_id
                                             and self.status.get('stop_latched') is True
                                             and self.status.get('home_retryable') is True
                                             and self.status_time is not None
                                             and time.monotonic() - self.status_time <= .75)
                try:
                    if not stopped_by_supervisor:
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
