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
        self.lock = threading.Lock()
        self.status, self.status_time = {}, None
        self.sub = rospy.Subscriber(self.ns + '/status', String, self.status_cb, queue_size=1)
        self.home = rospy.ServiceProxy(self.ns + '/home_to_lower_limit', Trigger)
        self.stop = rospy.ServiceProxy(self.ns + '/stop', Trigger)

    def status_cb(self, msg):
        try:
            state = json.loads(msg.data)
            if not isinstance(state, dict):
                return
            with self.lock:
                self.status, self.status_time = state, time.monotonic()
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

    def run(self):
        attempted = complete = False
        try:
            rospy.wait_for_service(self.ns + '/home_to_lower_limit', timeout=3)
            deadline = time.monotonic() + 3
            while self.status_time is None and not rospy.is_shutdown() and time.monotonic() < deadline:
                time.sleep(0.05)
            if rospy.is_shutdown():
                return 1
            state, _ = self.snapshot()
            if state.get('enabled') or state.get('busy') or not state.get('frame_confirmed'):
                raise RuntimeError('Home requires a disabled, idle axis and an explicitly confirmed retained frame.')
            started = time.monotonic()
            attempted = True
            result = self.home()
            if not result.success:
                attempted = False
                rospy.logerr('Home rejected: %s', result.message)
                banner(False, '收回请求被拒绝: ' + result.message)
                return 1
            rospy.loginfo('Home accepted; waiting for recovery engagement.')
            # 服务处理(使能握手)期间发布的状态帧仍是recovering=False,直接看守会把
            # 启动中帧误判为"未进入recovery"并stop误杀(2026-12-17实机复现);
            # 先等recovering出现(或已坐下限位的空跑完成),再进入完成看守.
            engaged = False
            while not rospy.is_shutdown() and time.monotonic() - started < 5:
                state, _ = self.snapshot()
                if state.get('recovering'):
                    engaged = True
                    break
                if not state.get('busy') and not state.get('enabled') and state.get('lower_limit'):
                    complete = True
                    rospy.loginfo('Home complete: lower limit active, stopped and disabled.')
                    banner(True, '已回位: 新鲜反馈确认下限位有效、停稳且撤使能。')
                    return 0
                time.sleep(0.05)
            if not engaged:
                raise RuntimeError('Home did not enter recovery; inspect /lift/status.')
            rospy.loginfo('Home engaged; waiting for fresh lower-limit and standstill feedback.')
            while not rospy.is_shutdown() and time.monotonic() - started < 1810:
                state, stamp = self.snapshot()
                if not state.get('busy') and not state.get('enabled') and state.get('lower_limit'):
                    complete = True
                    rospy.loginfo('Home complete: lower limit active, stopped and disabled.')
                    banner(True, '已回位: 新鲜反馈确认下限位有效、停稳且撤使能。')
                    return 0
                if not state.get('recovering'):
                    raise RuntimeError('Home interrupted; inspect /lift/status.')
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
