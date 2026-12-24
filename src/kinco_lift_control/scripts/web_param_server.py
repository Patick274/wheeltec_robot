#!/usr/bin/env python3
"""Authenticated LAN console for the existing ROS1 robot stack."""
import hmac
import json
import math
import os
from pathlib import Path
import secrets
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rospkg
import rospy
import yaml
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Int8, Time
from std_srvs.srv import SetBool
from kinco_lift_control.srv import TabletLift, UpdateSpeedZones
from kinco_lift.teleop import SpeedZones
from kinco_lift.keyboard_permit import ManualPermit
from kinco_lift.tablet_session import Session, stick
from kinco_lift.tablet_maps import Overlay
from kinco_lift.tablet_view import Scene


class WebTuner:
    LIFT_NS = '/lift'
    BASE_NS = '/combined_keyboard'

    def __init__(self):
        self.status, self.status_time = {}, None
        self.params, self.read_at = {}, -math.inf
        self.sub = rospy.Subscriber(self.LIFT_NS + '/status', String, self.status_cb, queue_size=1)
        self.update_srv = rospy.ServiceProxy(self.LIFT_NS + '/update_speed_zones', UpdateSpeedZones)

    def status_cb(self, msg):
        try:
            state = json.loads(msg.data)
            if isinstance(state, dict):
                self.status, self.status_time = state, time.monotonic()
        except (ValueError, TypeError):
            pass

    def fresh(self):
        return self.status_time is not None and time.monotonic() - self.status_time <= 0.75

    def lock_reason(self):
        if not self.fresh():
            return '升降反馈超时'
        s = self.status
        if not s.get('connected') or not s.get('feedback_valid') or s.get('error_status') or s.get('error_status2'):
            return '升降反馈异常'
        for key in ('enabled', 'drive_enabled', 'busy', 'stop_latched', 'recovering', 'stopping', 'can_reconnect_pending'):
            if s.get(key):
                return key
        if s.get('upper_escape_phase'):
            return 'upper_escape'
        return None

    def read_params(self):
        """每次实时读rosparam,保证与lift服务端persist后的最新值一致."""
        g = lambda key: rospy.get_param(self.LIFT_NS + '/' + key)
        counts = float(g('encoder_counts_per_rev'))
        mm_rev = float(g('mm_per_motor_rev'))
        return {
            'fast': float(g('keyboard_cruise_rpm')),
            'slow': float(g('keyboard_approach_rpm')),
            'up_slow': int(g('keyboard_up_slow_counts')),
            'down_slow': int(g('keyboard_down_slow_counts')),
            'margin': float(g('keyboard_stop_margin_mm')),
            'lower': int(g('keyboard_lower_position_counts')),
            'upper': int(g('keyboard_upper_position_counts')),
            'counts': counts,
            'mm_rev': mm_rev,
            'direction': int(rospy.get_param(self.LIFT_NS + '/up_direction', 1)),
            'max_rpm': float(rospy.get_param(self.LIFT_NS + '/max_motor_rpm', 1000.0)),
            'travel': float(g('travel_mm')),
            'max_speed': float(rospy.get_param(self.LIFT_NS + '/max_speed_mm_s', 37.5)),
            'base_linear': float(rospy.get_param(self.BASE_NS + '/base_linear_speed', 0.15)),
            'base_angular': float(rospy.get_param(self.BASE_NS + '/base_angular_speed', 0.25)),
        }

    def api_state(self):
        try:
            if time.monotonic()-self.read_at > 1:
                self.params, self.read_at = self.read_params(), time.monotonic()
            p = self.params
        except (rospy.ROSException, KeyError, TypeError, ValueError) as exc:
            return {'error': str(exc)}
        per_mm = p['counts'] / p['mm_rev']
        s = self.status if self.fresh() else {}
        vel_rpm = s.get('velocity_rpm')
        lock = self.lock_reason()
        return {
            'travel': p['travel'], 'max_speed': p['max_speed'], 'mm_rev': p['mm_rev'],
            'fast': p['fast'], 'slow': p['slow'],
            'up_mm': round((p['upper'] - p['up_slow']) / per_mm, 1),
            'down_mm': round((p['down_slow'] - p['lower']) / per_mm, 1),
            'margin': p['margin'],
            'base_linear': p['base_linear'], 'base_angular': p['base_angular'],
            'locked': bool(lock), 'lock_reason': lock or '',
            'enabled': bool(s.get('enabled')), 'busy': bool(s.get('busy')),
            'vel_rpm': vel_rpm, 'position_mm': s.get('position_mm'),
        }

    def api_lift(self, data):
        try:
            fast = float(data['fast'])
            slow = float(data['slow'])
            up_mm = float(data['up_mm'])
            down_mm = float(data['down_mm'])
            margin = float(data['margin'])
        except (KeyError, TypeError, ValueError):
            return {'success': False, 'message': '参数缺失或不是数值.'}
        if not all(math.isfinite(x) and x > 0 for x in (fast, slow, up_mm, down_mm, margin)):
            return {'success': False, 'message': '所有参数必须是正数.'}
        lock = self.lock_reason()
        if lock:
            return {'success': False, 'message': '升降柱处于%s状态;先停止并取消使能.' % lock}
        p = self.read_params()
        per_mm = p['counts'] / p['mm_rev']
        up_slow = int(p['upper'] - round(up_mm * per_mm))
        down_slow = int(p['lower'] + round(down_mm * per_mm))
        try:
            zones = SpeedZones({
                'keyboard_lower_position_counts': p['lower'],
                'keyboard_upper_position_counts': p['upper'],
                'keyboard_down_slow_counts': down_slow,
                'keyboard_up_slow_counts': up_slow,
                'keyboard_cruise_rpm': fast,
                'keyboard_approach_rpm': slow,
                'keyboard_stop_margin_mm': margin,
            }, p['counts'], p['mm_rev'], p['direction'])
        except (ValueError, OverflowError) as exc:
            return {'success': False, 'message': '本地校验失败: %s' % exc}
        if zones.fast > p['max_rpm'] or zones.fast * p['mm_rev'] / 60 > p['max_speed']:
            return {'success': False, 'message': '快速超过上限 %.4g rpm (%.4g mm/s).' % (p['max_rpm'], p['max_speed'])}
        try:
            resp = self.update_srv(fast, slow, up_slow, down_slow, margin)
        except rospy.ServiceException as exc:
            return {'success': False, 'message': 'update_speed_zones服务不可用: %s' % exc}
        return {'success': bool(resp.success), 'message': resp.message}

    def api_base(self, data):
        try:
            linear = float(data['linear'])
            angular = float(data['angular'])
        except (KeyError, TypeError, ValueError):
            return {'success': False, 'message': '参数缺失或不是数值.'}
        if not (math.isfinite(linear) and math.isfinite(angular) and
                0.01 <= linear <= 1.0 and 0.01 <= angular <= 2.0):
            return {'success': False, 'message': '线速度0.01-1.0 m/s,角速度0.01-2.0 rad/s.'}
        values = dict(base_linear_speed=round(linear, 4), base_angular_speed=round(angular, 4))
        path = Path(rospkg.RosPack().get_path('all_control_command'))/'config'/'base_speeds.yaml'
        with tempfile.NamedTemporaryFile(mode='w', dir=str(path.parent), delete=False) as f:
            yaml.safe_dump(values, f)
        os.replace(f.name, str(path))
        for key, val in values.items():
            rospy.set_param(self.BASE_NS + '/' + key, val)
        return {'success': True, 'message': '已保存底盘速度'}


class Console:
    def __init__(self, root):
        self.tuner = WebTuner()
        self.overlay = Overlay(root/'phm_maps', lambda: dict(rospy.get_published_topics()))
        self.scene = Scene(self.overlay)
        self.arm = {key: rospy.ServiceProxy('/outdoor_guard/arm_'+name, SetBool)
                    for key, name in [('tablet', 'tablet'), ('navigation', 'tablet_navigation')]}
        self.lift = rospy.ServiceProxy('/lift/tablet', TabletLift)
        self.pub = rospy.Publisher('/tablet/pulse', String, queue_size=1)
        self.session = Session(self.halt, self.pulse, ManualPermit(rospy))
        self.pending = False
        self.subs = [rospy.Subscriber('/manual/joy_intent', Time, lambda _: self.session.manual(), queue_size=1),
                     rospy.Subscriber('/cmd_vel_teleop', Twist, lambda _: self.session.manual(), queue_size=1),
                     rospy.Subscriber('/lift/keyboard_command', Int8,
                                      lambda m: self.session.manual() if m.data else None, queue_size=1)]
        threading.Thread(target=self.monitor, daemon=True).start()

    def monitor(self):
        session = self.session
        while not rospy.is_shutdown():
            with session.lock:
                session.check()
                op = session.active
                if op:
                    status = self.tuner.status
                    if not self.tuner.fresh() or op['session'] != status.get('session_id'):
                        session.stop('升降反馈中断或会话改变', True)
                    elif time.monotonic()-op['start'] > .45:
                        if op['kind'] in self.arm:
                            if not self.scene.guard.startswith(op['kind']+' / '):
                                session.stop('底盘授权结束 · '+self.scene.guard, notify=False)
                        elif status.get('tablet_operation') != op['op']:
                            session.stop('升降任务结束 · '+str(status.get('message', '')), notify=False)
            if self.overlay.lock.acquire(False):
                try:
                    self.overlay.check()
                    self.scene.expire_external()
                finally:
                    self.overlay.lock.release()
            time.sleep(.04)

    def pulse(self, op):
        self.pub.publish(String(data=json.dumps(dict(op, at=time.monotonic()), allow_nan=False)))

    def halt(self, op):
        try:
            if op['kind'] in self.arm:
                result = self.arm[op['kind']](False)
            else:
                result = self.lift(op['session'], op['op'], 'halt', time.monotonic(), 0, 0)
            if not result.success:
                self.session.reason = '停车未确认 · '+result.message
        except rospy.ServiceException as exc:
            self.session.reason = '停车服务异常，检查实际反馈 · '+str(exc)

    def state(self, lease):
        view = self.scene.view()
        view['params'] = self.tuner.api_state()
        view['lift'] = self.tuner.status if self.tuner.fresh() else {}
        view.update(self.session.view(lease))
        view['pending'] = self.pending
        return view

    def operate(self, action, data):
        session = self.session
        with session.lock:
            session.accept(action, data)
            if action == 'claim':
                return dict(lease=session.lease)
            if action in ('beat', 'release', 'stop'):
                return dict(message=session.reason, active=bool(session.active))
            if self.pending:
                raise ValueError('等待上个操作完成')
            s = self.tuner.status
            if not self.tuner.fresh() or not s.get('session_id'):
                raise ValueError('升降反馈超时')
            if action not in ('lift', 'base') and data.get('session') != s['session_id']:
                raise ValueError('CAN 会话已变化，请核对反馈')
            if s.get('busy') or s.get('home_active') or s.get('recovering') or s.get('tablet_active'):
                raise ValueError('升降正在动作，请先停稳')
            if not self.scene.guard.startswith('manual / '):
                raise ValueError('等待底盘控制权释放 · '+self.scene.guard)
            if action != 'drive' and s.get('home_interlock', '等待停车反馈'):
                raise ValueError(s.get('home_interlock') or '等待停车反馈')
            if action == 'initial':
                self.scene.pose(data)
                return dict(message='已发送初始位姿，请核对雷达与地图重合情况')
            if action in ('drive', 'goal', 'manual', 'position', 'disable', 'up', 'down', 'target'):
                return self.motion(action, data, s)
            self.pending = True
        # No lock around file I/O, launch shutdown or tuning RPC.
        try:
            if action in ('lift', 'base'):
                reply = (self.tuner.api_lift if action == 'lift' else self.tuner.api_base)(data)
                self.tuner.read_at = -math.inf
                if not reply['success']:
                    raise ValueError(reply['message'])
                return reply
            return dict(message=self.overlay.execute(action, data))
        finally:
            self.pending = False

    def motion(self, action, data, s):
        kind = {'drive': 'tablet', 'goal': 'navigation'}.get(action, action)
        op = dict(kind=kind, op=secrets.token_hex(12), session=s['session_id'], start=time.monotonic())
        if kind == 'tablet':
            p = self.tuner.params
            linear, angular = p['base_linear'], p['base_angular']
            if not (0 < linear <= 1 and 0 < angular <= 2):
                raise ValueError('底盘速度参数无效')
            op.update(linear=linear, angular=angular)
            op['x'], op['w'] = stick(data, linear, angular)
        if kind in self.arm:
            result = self.arm[kind](True)
            if not result.success:
                raise ValueError(result.message)
            self.session.begin(op)
            try:
                self.pulse(op)
                if kind == 'navigation':
                    self.scene.pose(data, op['op'])
            except Exception:
                self.session.stop('启动失败')
                raise
        else:
            height, speed = float(data.get('height', 0)), float(data.get('speed', 0))
            if not all(map(math.isfinite, (height, speed))):
                raise ValueError('目标高度或速度无效')
            result = self.lift(s['session_id'], op['op'], kind, time.monotonic(), height, speed)
            if not result.success:
                raise ValueError(result.message)
            if kind in ('up', 'down', 'target'):
                self.session.begin(op)
            else:
                return dict(message='请求已受理，请核对使能和模式反馈')
        return dict(op=op['op'], message='指令已受理，请以实测反馈为准')

    def shutdown(self):
        self.session.stop('服务退出', True)
        with self.overlay.lock:
            self.overlay.stop()


class Handler(BaseHTTPRequestHandler):
    timeout = 4

    def log_message(self, fmt, *args):
        pass

    def send(self, body, mime='application/json', status=200):
        if isinstance(body, dict):
            body = json.dumps(body, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def auth(self):
        if hmac.compare_digest(self.headers.get('Authorization', '').encode(), self.server.key):
            return True
        self.send(dict(message='配对密钥不正确'), status=401)
        return False

    def do_GET(self):
        if self.path in self.server.assets:
            return self.send(*self.server.assets[self.path])
        if not self.auth():
            return
        try:
            app = self.server.app
            if self.path == '/api/state':
                return self.send(app.state(self.headers.get('X-Lease')))
            for snap in (app.overlay.snapshot, app.scene.previous):
                if snap and self.path == '/api/map/'+snap.meta['revision']:
                    return self.send(snap.render(), 'image/png')
            self.send({}, status=404)
        except (ValueError, OSError, rospy.ROSException) as exc:
            self.send(dict(message=str(exc)), status=503)

    def do_POST(self):
        if not self.auth():
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not self.path.startswith('/api/') or not 0 < size <= 4096:
                raise ValueError('请求长度或路径异常')
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError('无效请求')
            result = self.server.app.operate(self.path[5:], data)
            self.send(dict(result, success=True))
        except (ValueError, TypeError, KeyError, OverflowError, OSError, rospy.ROSException,
                rospy.ServiceException) as exc:
            self.send(dict(success=False, message=str(exc)), status=409)


def main():
    rospy.init_node('web_param_server')
    home = Path(os.environ.get('ROS_HOME', str(Path.home()/'.ros')))
    home.mkdir(parents=True, exist_ok=True)
    key = home/'phm_tablet.key'
    if not key.exists():
        with os.fdopen(os.open(str(key), os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600), 'w') as f:
            f.write(secrets.token_hex(12)+'\n')
    key.chmod(0o600)
    secret = key.read_text(encoding='ascii').strip()
    if len(secret) < 16:
        raise ValueError('Invalid tablet key')
    web = Path(rospkg.RosPack().get_path('kinco_lift_control'))/'web'
    port = int(rospy.get_param('~port', 8088))
    httpd = ThreadingHTTPServer((rospy.get_param('~bind', '0.0.0.0'), port), Handler)
    httpd.key = ('Bearer '+secret).encode()
    httpd.assets = {url: ((web/name).read_bytes(), mime+'; charset=utf-8')
                    for url, name, mime in [('/', 'index.html', 'text/html'),
                                            ('/app.js', 'app.js', 'text/javascript'),
                                            ('/app.css', 'app.css', 'text/css')]}
    httpd.app = Console(home)
    rospy.on_shutdown(httpd.app.shutdown)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    rospy.loginfo('PHM trusted LAN console port %d, pairing key file %s', port, key)
    rospy.on_shutdown(httpd.shutdown)
    rospy.spin()


if __name__ == '__main__':
    main()
