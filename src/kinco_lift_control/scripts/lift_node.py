#!/usr/bin/env python3
"""ROS1入口:读取配置,订阅底盘状态,提供升降服务并定期发布反馈.

roslaunch kinco_lift_control lift.launch:默认连接实物，运动授权取决于加载的配置。
roslaunch kinco_lift_control lift.launch simulate:=true:内存模拟,不打开CAN.
详细步骤和文件关系见包根目录explain.yaml.
"""
import atexit
import json
import math
import threading
import time
import uuid
from types import SimpleNamespace

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, Int8, String, UInt64, Time
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse
from kinco_lift_control.srv import MoveLift, MoveLiftResponse, JogLift, JogLiftResponse
from kinco_lift_control.srv import MoveTopHeight, MoveTopHeightResponse
from kinco_lift_control.srv import TabletLift, TabletLiftResponse
from kinco_lift_control.srv import UpdateSpeedZones, UpdateSpeedZonesResponse
from kinco_lift.canopen import CanError, SdoClient, SocketCan
from kinco_lift.controller import LiftConfig, LiftController, LiftError, LiftReject
from kinco_lift.interlock import ParkingInterlock
from kinco_lift.keyboard_permit import ManualPermit
from kinco_lift import persist
from kinco_lift.exit_trace import record, run_traced
from kinco_lift.simulator import SimulatedCan
from dynamic_reconfigure.server import Server as DynServer
from kinco_lift_control.cfg import LiftSpeedZonesConfig


class LiftNode:
    """ROS适配层;运动决策委托LiftController,协议收发委托SdoClient."""
    def __init__(self):
        params = rospy.get_param('~', {})
        self.simulate = bool(params.get('simulate', False))
        self.session_id = uuid.uuid4().hex
        self.home_id = None
        self.interrupted_home_id = None
        self.last_manual_input = None
        self.tablet_op = None
        self.tablet_stamp = self.tablet_blocked = -float('inf')
        self.joy_lease_at = None
        self.joy_owned_home = False
        self.can_retry_at = None
        self.can_recovery_attempts = 0
        self.can_recovery_state = 'online'
        self.can_recovery_detail = ''
        self.cfg = LiftConfig(params)
        # update_speed_zones热更新成功后写回此yaml;缺省不持久化只告警.
        self.config_path = params.get('config_path')
        require_feedback = bool(params.get('require_base_feedback', params.get('require_base_stationary', True)))
        if not self.simulate and not require_feedback:
            raise LiftError('Physical operation requires fresh chassis feedback.')
        self.allow_moving = bool(params.get('allow_lift_while_base_moving', True))
        self.home_spike_grace = float(params.get('home_odom_spike_grace_s', 0))
        if not math.isfinite(self.home_spike_grace) or not 0 <= self.home_spike_grace <= 0.15:
            raise LiftError('home_odom_spike_grace_s must be within 0..0.15.')
        self.base_motion_requested = False
        # 自动底盘请求只参与许可握手(心跳丢失即撤销);速度帽不看它,只看/cmd_vel命令.
        self.base_auto_hold = False
        self.base_request_id = 0
        self.base_request_time = None
        self.parking = ParkingInterlock(
            required=require_feedback,
            odom_timeout=params.get('odom_timeout_s', 0.5),
            stationary_s=params.get('base_stationary_s', 1),
            linear_threshold=params.get('base_linear_noise_m_s', 0.005),
            angular_threshold=params.get('base_angular_noise_rad_s', 0.01),
            cmd_deadband_linear=params.get('base_linear_cmd_deadband_m_s', 0.001),
            cmd_deadband_angular=params.get('base_angular_cmd_deadband_rad_s', 0.002),
            motion_threshold_linear=params.get('base_linear_motion_m_s', 0.02),
            motion_threshold_angular=params.get('base_angular_motion_rad_s', 0.05))
        node_id = int(params.get('node_id', 1))
        # simulate是明确的传输层选择;真实模式不会用模拟标定值填补未知参数.
        transport = (SimulatedCan(node_id, self.cfg.counts or 65536,
                                  self.cfg.mm_rev or 2.25,
                                  ((self.cfg.zones.upper - self.cfg.zones.lower) * self.cfg.mm_rev / self.cfg.counts
                                   if self.cfg.zones else self.cfg.travel or 200), self.cfg.direction,
                                  self.cfg.zones.lower if self.cfg.zones else 0)
                     if self.simulate else SocketCan(params.get('can_interface', 'can0'), exclusive_node=node_id))
        sdo = SdoClient(transport, node_id, float(params.get('sdo_timeout_s', 0.15)))
        self.axis = LiftController(sdo, self.cfg,
                                   self.parking.health_reason if self.allow_moving else self.parking.reason,
                                   self.current_speed_cap, recovery_interlock=self.parking.reason,
                                   home_running_interlock=self.home_running_reason)
        # rospy.on_shutdown只在signal_shutdown时运行;崩溃退出的未处理异常不触发它,
        # 必须另挂解释器级兜底,否则驱动器残留60FF继续溜车(2026-10-27事故).
        atexit.register(self.failsafe_shutdown)
        self.action_lock = threading.RLock()  # ROS服务线程与轮询线程共享同一控制轴.
        self.closing = False
        self.status_pub = rospy.Publisher('~status', String, queue_size=1, latch=True)
        self.manual_pub = rospy.Publisher('~manual_state', String, queue_size=1)
        self.height_pub = rospy.Publisher('~position_mm', Float64, queue_size=1)
        self.top_height_pub = rospy.Publisher('~top_height_m', Float64, queue_size=1)
        # 不锁存;底盘必须同时检查消息新鲜度,节点退出不能沿用旧许可.
        self.base_permission_pub = rospy.Publisher('~base_motion_permitted', Bool, queue_size=1)
        self.base_permit_pub = rospy.Publisher('~base_motion_permit', UInt64, queue_size=1)
        self.busy_pub = rospy.Publisher('~busy', Bool, queue_size=1, latch=True)
        self.odom_sub = rospy.Subscriber(params.get('base_odom_topic', '/odom'),
                                         Odometry, self.odom_cb, queue_size=1)
        self.cmd_sub = rospy.Subscriber(params.get('base_command_topic', '/cmd_vel'),
                                        Twist, self.cmd_cb, queue_size=1)
        self.base_request_sub = rospy.Subscriber('~base_motion_request', UInt64,
                                                 self.base_request_cb, queue_size=1, tcp_nodelay=True)
        self.tablet_permit, self.tablet_grant = ManualPermit(rospy), None
        self.tablet_pulses = rospy.Subscriber('/tablet/pulse', String, self.tablet_pulse, queue_size=1)
        self.tablet_manual = rospy.Subscriber('/manual/joy_intent', Time, self.manual_takeover, queue_size=1)
        self.tablet_teleop = rospy.Subscriber('/cmd_vel_teleop', Twist, self.manual_takeover, queue_size=1)
        self.keyboard_sub = rospy.Subscriber('~keyboard_command', Int8,
                                             self.keyboard_cb, queue_size=1, tcp_nodelay=True)
        self.joy_lease_sub = rospy.Subscriber('~joy_home_lease', Time,
                                              self.joy_lease_cb, queue_size=1, tcp_nodelay=True)
        # 私有名称~会随launch中的节点名lift展开为/lift/enable等.
        self.services = [
            rospy.Service('~tablet', TabletLift, self.tablet),
            rospy.Service('~enable', SetBool, self.enable),
            rospy.Service('~stop', Trigger, self.stop),
            rospy.Service('~reset_fault', Trigger, self.reset),
            rospy.Service('~acknowledge_home_stop', Trigger, self.acknowledge_home_stop),
            rospy.Service('~acknowledge_can_reconnect', Trigger, self.acknowledge_can_reconnect),
            rospy.Service('~reference_here', Trigger, self.reference),
            rospy.Service('~reference_from_frame', Trigger, self.reference_from_frame),
            rospy.Service('~recover_to_lower_limit', Trigger, self.recover_to_lower_limit),
            rospy.Service('~home_to_lower_limit', Trigger, self.home_to_lower_limit),
            rospy.Service('~home_from_joy', Trigger, lambda req: self.home_to_lower_limit(req, from_joy=True)),
            rospy.Service('~interrupt_home', Trigger, self.interrupt_home),
            rospy.Service('~escape_upper_limit', Trigger, self.escape_upper_limit),
            rospy.Service('~move', MoveLift, self.move),
            rospy.Service('~jog', JogLift, self.jog),
            rospy.Service('~enable_keyboard', SetBool, self.enable_keyboard),
            rospy.Service('~prepare_manual', Trigger, self.prepare_manual),
            rospy.Service('~confirm_keyboard_coordinates', Trigger, self.confirm_keyboard),
            rospy.Service('~keyboard_stop', Trigger, self.keyboard_stop),
            rospy.Service('~update_speed_zones', UpdateSpeedZones, self.update_speed_zones)]
        self.services.extend([
            rospy.Service('~move_top_height', MoveTopHeight, self.move_top_height),
            rospy.Service('~request_base_motion', SetBool, self.request_base_motion)])
        self.poll_hz = float(params.get('poll_hz', 10))
        if not math.isfinite(self.poll_hz) or not 5 <= self.poll_hz <= 20:
            raise LiftError('poll_hz must be between 5 and 20.')
        # rqt调参入口;mm友好值,回调内部换算counts.首次回调只同步显示不调update.
        self._dyn_first = True
        self.dyn_zones_srv = DynServer(LiftSpeedZonesConfig, self.dyn_zones_cb, namespace='~')
        rospy.on_shutdown(self.shutdown)
        rospy.logwarn('SIMULATION: no physical CAN access.' if self.simulate else
                      'FD125 started without motion authorization. CAN reconnection keeps motion locked.')
        if not self.cfg.motion_enabled:
            rospy.logwarn('READ ONLY: calibrate YAML and verify drive limits before enabling.')

    def odom_cb(self, msg):
        """底盘实测速度回调;默认订阅现有底盘发布的/odom."""
        t = msg.twist.twist
        self.parking.odometry(t.linear.x, t.linear.y, t.angular.z)
        self._run(self.axis.apply_speed_limits)

    def cmd_cb(self, msg):
        """非零底盘命令立即请求100rpm上限,不等车轮已经开始转动."""
        self.parking.command(msg.linear.x, msg.linear.y, msg.angular.z)
        self._run(self.axis.apply_speed_limits)

    def current_speed_cap(self):
        """低速帽只看"操作者正在给底盘发命令";柱子晃动/门控请求/odom噪声不再压速."""
        if self.base_motion_requested or self.parking.command_active():
            return min(self.cfg.max_rpm, self.cfg.moving_max_rpm)
        return self.cfg.max_rpm

    def base_request_cb(self, msg):
        """非零序号持续申请底盘运动许可;0只有在底盘确认停稳后才释放自动请求标记."""
        def request():
            self.base_request_id = int(msg.data)
            self.base_request_time = time.monotonic()
            if self.base_request_id:
                self.base_auto_hold = True
            elif not self.parking.reason():
                self.base_auto_hold = False
            self.axis.apply_speed_limits()
        self._run(request)

    def base_permit_id(self, status):
        if (not self.base_request_id or self.base_request_time is None or
                time.monotonic() - self.base_request_time > 0.3):
            return 0
        return self.base_request_id if self.base_permission(status) else 0

    def request_base_motion(self, req):
        def request():
            self.base_motion_requested = bool(req.data)
            self.axis.apply_speed_limits()
            self.axis.poll()  # 返回许可前必须重新读取实际速度,不能沿用旧的静止读数.
        with self.action_lock:
            accepted, message = self._run(request)
            if accepted and req.data:
                ready = self.base_permission(self.axis.status())
                return SetBoolResponse(ready, 'Base motion permitted under retained 100rpm cap.' if ready else
                                       '100rpm cap requested, but actual speed/health is not ready; do not drive, retry later.')
            return SetBoolResponse(accepted, message)

    def base_permission(self, status):
        if self.cfg.counts <= 0:
            return False
        auto_fresh = (self.base_auto_hold and self.base_request_id and self.base_request_time is not None
                      and time.monotonic() - self.base_request_time <= 0.3)
        requested_rpm = abs(status['commanded_rpm']) if self.axis.control_mode == 3 else status['profile_rpm']
        return bool((self.base_motion_requested or auto_fresh) and not status.get('upper_escape_phase')
                    and not status.get('recovering')
                    and status['connected'] and not status['error_status']
                    and (status['drive_enabled'] is False or
                         (status['drive_enabled'] is True and status['enabled']))
                    and not status['error_status2'] and not status['stop_latched']
                    and not self.parking.health_reason()
                    and abs(status['velocity_raw']) <= self.cfg.velocity_raw(self.cfg.moving_max_rpm)
                    and requested_rpm <= self.cfg.moving_max_rpm
                    and (self.allow_moving or not status['enabled']))

    def _run(self, operation):
        """统一串行服务入口;请求失败时返回原因,已使能轴会进入停机锁定.

        校验拒绝(LiftReject)只回绝不锁存——什么都没发生,不是故障;
        驱动器/通信/完整性异常(LiftError等)在接管过驱动器时才fail锁存.
        """
        request_session = self.session_id
        with self.action_lock:
            if self.session_id != request_session:
                return False, 'CAN session changed while waiting; submit a new command.'
            if self.closing:
                return False, 'Node shutting down.'
            if self.axis.sdo.poisoned:
                return False, 'CAN unavailable: ' + (self.axis.last_can_error or self.axis.sdo.poison_reason)
            try:
                operation()
                return True, 'Accepted. Inspect /lift/status for completion and faults.'
            except LiftReject as exc:
                rospy.logwarn('Lift request rejected: %s', exc)
                return False, str(exc)
            except (CanError, OSError, LiftError, ValueError, OverflowError) as exc:
                if self.axis.armed or self.axis.guard_active or self.axis.sdo.poisoned:
                    self.axis.fail(exc)
                rospy.logwarn('Lift request rejected: %s', exc)
                return False, str(exc)

    def enable(self, req):
        """SetBool:true显式使能,false在停稳后取消使能."""
        return SetBoolResponse(*self._run(self.axis.enable if req.data else self.axis.disable))

    def reset(self, req):
        """Trigger:人工复位故障和停止锁存,同时撤销会话零点."""
        return TriggerResponse(*self._run(self.axis.reset))

    def acknowledge_home_stop(self, req):
        with self.action_lock:
            ok, message = self._run(self.axis.acknowledge_home_stop)
            return TriggerResponse(ok, '回位监督停止核验 | {} | {}'.format(message, self.feedback_detail()))

    def acknowledge_can_reconnect(self, req):
        with self.action_lock:
            ok, message = self._run(self.axis.acknowledge_can_reconnect)
            return TriggerResponse(ok, 'CAN复联核验 | {} | {}'.format(message, self.feedback_detail()))

    def feedback_detail(self):
        s = self.axis.status()
        return ('session={} SW=0x{:04X} drive={} rpm={} counts={} lower={} upper={} '
                'frame={} error=0x{:04X}/0x{:04X} {}').format(
                    self.session_id, s['statusword'], s['drive_enabled'], s['velocity_rpm'],
                    s['position_counts'], s['lower_limit'], s['upper_limit'], s['frame_confirmed'],
                    s['error_status'], s['error_status2'], s['message'])

    def prepare_manual(self, req):
        """RB 单次事务。只允许复用本节点已拥有的手动轴，绝不接管外部使能。"""
        axis = self.axis
        deadline = time.monotonic() + .35
        generation = None
        request_session = self.session_id
        stage = '检查会话'
        ready = False

        def advance():
            nonlocal generation, stage, ready
            if self.session_id != request_session:
                raise LiftReject('CAN session changed during manual preparation; press RB again.')
            if axis.latched and axis.can_reconnect_pending:
                stage = '核验CAN复联'
                axis.acknowledge_can_reconnect()
            if axis.latched and axis.home_retryable:
                stage = '核验回位监督停止'
                axis.acknowledge_home_stop()
            if axis.latched or axis.stopping or axis.sdo.poisoned:
                raise LiftReject('Fault/stop or invalid CAN session: ' + axis.last_error)
            if axis.recovering or axis.upper_escape_phase or (axis.armed and axis.control_mode != 3):
                raise LiftReject('Another operation owns the lift; manual takeover blocked.')
            if generation is None:
                if axis.armed:
                    axis.operator_halt()
                generation = axis.manual_generation
            if generation != axis.manual_generation:
                raise LiftReject('New command during preparation; cancelled.')
            stage = '检查停稳反馈'
            axis.poll()
            if axis.busy or abs(axis.velocity) > self.cfg.velocity_raw(1):
                if time.monotonic() >= deadline:
                    raise LiftReject('Standstill not confirmed within 350 ms.')
                return
            stage = '核验下限位或本会话坐标'
            axis.confirm_keyboard_coordinates(resume=True)
            if not axis.armed:
                stage = '驱动使能握手'
                axis.enable(keyboard=True)
            stage = '核验手动使能反馈'
            axis.poll()
            if not axis.armed or not axis.word & 4 or axis.control_mode != 3 or axis.busy:
                raise LiftError('Manual mode/standstill not confirmed by drive.')
            axis.manual_generation += 1
            axis.neutral_required = True
            ready = True

        while True:
            with self.action_lock:
                ok, message = self._run(advance)
                if not ok or ready:
                    return TriggerResponse(ok, '{} | {} | {}'.format(stage, message, self.feedback_detail()))
            time.sleep(.025)

    def enable_keyboard(self, req):
        if req.data:
            return SetBoolResponse(*self._run(lambda: self.axis.enable(keyboard=True)))
        # LB 的 halt 应答只表示已请求停车。仅对已经零速的手动指令等减速完成。
        # 间隔期间不持锁，不排队后台失能，任何新动作都使旧请求失效。
        axis = self.axis
        deadline = time.monotonic() + 0.35
        generation = None

        def check_stop():
            nonlocal generation
            manual_stop = (axis.armed and axis.control_mode == 3 and not axis.command_rpm
                           and not axis.key_direction and not axis.recovering
                           and not axis.upper_escape_phase and not axis.stopping and not axis.latched)
            if generation is not None and (not manual_stop or generation != axis.manual_generation):
                raise LiftReject('Lift command changed while stopping; disable cancelled.')
            if manual_stop:
                generation = axis.manual_generation
                axis.poll()
                if time.monotonic() >= deadline:
                    raise LiftReject('Standstill not confirmed in time; check /lift/status before retrying LB.')
                if axis.busy:
                    return
            axis.disable()  # 再读反馈并执行原有停稳检查。

        while True:
            with self.action_lock:
                ok, message = self._run(check_stop)
                if not ok or generation is None or not axis.armed:
                    return SetBoolResponse(ok, '停稳与失能 | {} | {}'.format(message, self.feedback_detail()))
            time.sleep(0.025)

    def confirm_keyboard(self, req):
        with self.action_lock:
            ok, message = self._run(self.axis.confirm_keyboard_coordinates)
            return TriggerResponse(ok, '坐标核验 | {} | {}'.format(message, self.feedback_detail()))

    def keyboard_stop(self, req):
        self.manual_takeover(req)
        ok, message = self._run(self.axis.operator_halt)
        return TriggerResponse(ok, 'Halt requested; confirm actual standstill in /lift/status.' if ok else message)

    def update_speed_zones(self, req):
        ok, message = self._run(
            lambda: self.axis.update_speed_zones(req.fast_rpm, req.slow_rpm,
                                                 req.up_slow_counts, req.down_slow_counts,
                                                 req.stop_margin_mm))
        if ok:
            try:
                self._persist_zones(req.fast_rpm, req.slow_rpm, req.up_slow_counts,
                                    req.down_slow_counts, req.stop_margin_mm)
            except (OSError, ValueError) as exc:
                message = 'Hot-updated, but yaml persist failed (restart reverts): %s' % exc
                rospy.logerr(message)
        return UpdateSpeedZonesResponse(ok, message)

    def _persist_zones(self, fast, slow, up_slow, down_slow, margin):
        """热更新成功后统一持久化:set_param+写回config_path yaml,供rqt/Web/TUI共用."""
        values = {
            'keyboard_cruise_rpm': repr(float(fast)),
            'keyboard_approach_rpm': repr(float(slow)),
            'keyboard_up_slow_counts': str(int(up_slow)),
            'keyboard_down_slow_counts': str(int(down_slow)),
            'keyboard_stop_margin_mm': repr(float(margin)),
        }
        for key, val in values.items():
            rospy.set_param('~' + key, int(val) if key.endswith('_counts') else float(val))
        if self.config_path:
            persist.write_lift_yaml(self.config_path, values)
        else:
            rospy.logwarn('No config_path param; speed zones hot-updated but not persisted to yaml.')

    def dyn_zones_cb(self, config, level):
        """rqt速度区调参回调;armed/运动中拒绝并把显示值回滚为当前zones."""
        zones = self.cfg.zones
        if zones is None:
            return config
        if self._dyn_first:
            self._dyn_first = False
            return self._zones_config(config, zones)
        per_mm = self.cfg.counts / self.cfg.mm_rev
        up_slow = int(zones.upper - round(config['up_slow_distance_mm'] * per_mm))
        down_slow = int(zones.lower + round(config['down_slow_distance_mm'] * per_mm))
        try:
            self.axis.update_speed_zones(config['cruise_rpm'], config['approach_rpm'],
                                         up_slow, down_slow, config['stop_margin_mm'])
            self._persist_zones(config['cruise_rpm'], config['approach_rpm'],
                                up_slow, down_slow, config['stop_margin_mm'])
        except (LiftError, ValueError, OverflowError, OSError) as exc:
            rospy.logwarn('Dynamic zones update rejected: %s; rollback to current values.', exc)
            return self._zones_config(config, zones)
        return config

    def _zones_config(self, config, zones):
        """config显示值同步为当前zones(回滚或首次初始化)."""
        per_mm = self.cfg.counts / self.cfg.mm_rev
        config['cruise_rpm'] = zones.fast
        config['approach_rpm'] = zones.slow
        config['up_slow_distance_mm'] = round((zones.upper - zones.up_switch) / per_mm, 1)
        config['down_slow_distance_mm'] = round((zones.down_switch - zones.lower) / per_mm, 1)
        config['stop_margin_mm'] = zones.margin_mm
        return config

    def end_tablet(self):
        if self.tablet_op:
            self.tablet_op = None
            self.axis.operator_halt()

    def manual_takeover(self, _):
        with self.action_lock:
            self.tablet_blocked = time.monotonic()
            if self.tablet_op:
                self._run(self.end_tablet)

    def tablet(self, req):
        """Same-host requests only. Preparation never starts a move or resets a fault."""
        def execute():
            axis, cmd, now = self.axis, req.command, time.monotonic()
            if req.session_id != self.session_id or not req.operation:
                raise LiftReject('升降会话已改变，请刷新状态')
            if cmd == 'halt':
                if self.tablet_op == req.operation:
                    self.end_tablet()
                return
            grant, blocked = self.tablet_permit.snapshot()
            if grant is None:
                raise LiftReject(blocked)
            if not 0 <= now-req.sent <= .25 or req.sent <= self.tablet_stamp:
                raise LiftReject('平板指令过期')
            self.tablet_stamp = req.sent
            if now-self.tablet_blocked < .6 or self.tablet_op or axis.busy or axis.stopping:
                raise LiftReject('人工接管或升降尚未停止')
            reason = self.parking.reason()
            if reason:
                raise LiftReject(reason)
            if axis.latched or axis.recovering or axis.upper_escape_phase or axis.home_active:
                raise LiftReject('故障、回位或恢复中，禁止平板接管')
            if cmd == 'disable':
                axis.disable()
                return
            if cmd in ('manual', 'position'):
                if axis.armed:
                    raise LiftReject('切换模式前请先停稳，确认支撑后单独失能')
                axis.confirm_keyboard_coordinates()
                axis.enable(keyboard=cmd == 'manual')
                return
            if cmd not in ('up', 'down', 'target') or not axis.armed:
                raise LiftReject('请先选择升降模式并使能')
            if cmd == 'target':
                axis.move(req.height_mm, req.speed_mm_s)
            else:
                if axis.control_mode != 3:
                    raise LiftReject('请先选择手动模式')
                axis.keyboard_command(0)
                axis.keyboard_command(1 if cmd == 'up' else -1)
                if not axis.key_direction:
                    raise LiftReject(axis.last_error or '限位或未停稳')
            self.tablet_op, self.tablet_kind = req.operation, cmd
            self.tablet_grant = grant
            if grant != self.tablet_permit.snapshot()[0]:
                self.end_tablet()
                raise LiftReject('手柄已接管或仲裁中断')

        return TabletLiftResponse(*self._run(execute))

    def tablet_pulse(self, msg):
        try:
            data = json.loads(msg.data)
            stamp, op, kind = float(data['at']), data['op'], data['kind']
        except (TypeError, KeyError, ValueError, OverflowError):
            return
        with self.action_lock:
            now = time.monotonic()
            if (not self.tablet_op or op != self.tablet_op or kind != self.tablet_kind
                    or not 0 <= now-stamp <= .25 or stamp <= self.tablet_stamp
                    or self.tablet_permit.snapshot()[0] != self.tablet_grant
                    or now-self.tablet_stamp > .35 or self.parking.reason()):
                return
            self.tablet_stamp = stamp
            if kind != 'target':
                if not self.axis.key_direction or self.axis.neutral_required:
                    self.tablet_op = None
                elif not self._run(lambda: self.axis.keyboard_command(1 if kind == 'up' else -1))[0]:
                    self._run(self.end_tablet)

    def keyboard_cb(self, msg):
        with self.action_lock:
            if msg.data:
                self.manual_takeover(msg)
            elif self.tablet_op:
                return  # idle keyboard neutral; explicit keyboard_stop still preempts
            self.last_manual_input = time.monotonic()
            self._run(lambda: self.axis.keyboard_command(msg.data))

    def reference(self, req):
        """Trigger:静止下限位处记零;不是自动找下限位."""
        return TriggerResponse(*self._run(self.axis.reference_here))

    def recover_to_lower_limit(self, req):
        """Trigger:启动受监督的回下限位恢复;回执只代表启动,完成/故障看status."""
        return TriggerResponse(*self._run(self.axis.recover_to_lower_limit))

    def reference_from_frame(self, req):
        """Trigger:高位受困应急锚点;帧完好核验后参考锚到zones.lower,到家后必须物理对零."""
        return TriggerResponse(*self._run(self.axis.reference_from_frame))

    def joy_lease_cb(self, msg):
        stamp = msg.data.to_sec()
        age = rospy.Time.now().to_sec() - stamp
        self.joy_lease_at = time.monotonic() - age if stamp > 0 and 0 <= age <= .5 else None

    def joy_lease_valid(self):
        stamp = self.joy_lease_at
        return stamp is not None and 0 <= time.monotonic() - stamp <= .5

    def home_running_reason(self):
        if self.joy_owned_home and not self.joy_lease_valid():
            return 'Gamepad home lease expired; stopping supervised descent.'
        return self.parking.home_running_reason(self.home_spike_grace)

    def home_to_lower_limit(self, req, from_joy=False):
        with self.action_lock:
            if self.axis.recovering or self.axis.home_active:
                return TriggerResponse(False, 'Another supervised recovery is already active.')
            if from_joy and not self.joy_lease_valid():
                return TriggerResponse(False, 'No fresh gamepad home lease.')
            self.joy_owned_home = from_joy
            ok, message = self._run(lambda: self.axis.home_to_lower_limit(
                rospy.get_param('~home_cruise_rpm', 100),
                rospy.get_param('~home_approach_rpm', 100)))
            if ok:
                self.home_id = uuid.uuid4().hex
            return TriggerResponse(ok, 'home_id={} | {} | {}'.format(
                self.home_id if ok else '-', message, self.feedback_detail()))

    def interrupt_home(self, req):
        with self.action_lock:
            active = self.axis.home_active
            ok, message = self._run(self.axis.interrupt_home)
            if not ok:
                return TriggerResponse(ok, message + ' | ' + self.feedback_detail())
            if active:
                self.interrupted_home_id = self.home_id
        result = self.enable_keyboard(SimpleNamespace(data=False))
        return TriggerResponse(result.success, result.message)

    def escape_upper_limit(self, req):
        """Trigger:受监督下行释放上限位;完成后保持使能,不自动建参考."""
        return TriggerResponse(*self._run(self.axis.escape_upper_limit))

    def move(self, req):
        """MoveLift:height_mm是绝对伸出高度,speed_mm_s是正的线速度."""
        return MoveLiftResponse(*self._run(lambda: self.axis.move(req.height_mm, req.speed_mm_s)))

    def jog(self, req):
        """JogLift:distance_mm正数上升,负数下降,一次只执行有限步长."""
        return JogLiftResponse(*self._run(lambda: self.axis.move(req.distance_mm, req.speed_mm_s, jog=True)))

    def move_top_height(self, req):
        return MoveTopHeightResponse(*self._run(lambda: self.axis.move_top_height(req.target_height_m)))

    def stop(self, req):
        """停机回执只说明通信写入结果,实际停稳继续看status/busy."""
        with self.action_lock:
            confirmed = self.axis.stop()
        message = ('Stop write acknowledged; confirm actual standstill in feedback.'
                   if confirmed else 'Stop not acknowledged (or axis already disabled). Use hardware emergency stop if moving.')
        return TriggerResponse(confirmed, message)

    def publish(self):
        """JSON包含计数,参考,故障与限位;未知毫米高度为null,暂不发布高度话题."""
        status = self.axis.status()
        actual_limit = (self.cfg.velocity_raw(self.cfg.moving_max_rpm) if self.cfg.counts > 0 else None)
        base_permitted = self.base_permission(status)
        status.update(tablet_active=bool(self.tablet_op), tablet_operation=self.tablet_op,
                      session_id=self.session_id, home_id=self.home_id,
                      interrupted_home_id=self.interrupted_home_id,
                      can_recovery_state=self.can_recovery_state,
                      can_recovery_attempts=self.can_recovery_attempts,
                      can_recovery_detail=self.can_recovery_detail,
                      manual_input_recent=(self.last_manual_input is not None and
                                           time.monotonic() - self.last_manual_input < .25),
                      simulate=self.simulate, motion_allowed=self.cfg.motion_enabled,
                      parking_interlock=(self.parking.health_reason() if self.allow_moving else self.parking.reason()),
                      home_interlock=self.parking.reason(),
                      home_running_interlock=self.parking.home_running_reason(self.home_spike_grace),
                      home_odom_spike_grace_s=self.home_spike_grace,
                      base_speed_limit_rpm=self.current_speed_cap(),
                      base_motion_requested=self.base_motion_requested,
                      base_auto_hold=self.base_auto_hold,
                      base_request_id=self.base_request_id,
                      base_motion_permitted=base_permitted,
                      base_speed_violation=bool(actual_limit is not None
                                                and self.current_speed_cap() <= self.cfg.moving_max_rpm
                                                and abs(status['velocity_raw']) > actual_limit))
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        # 同机手柄只消费状态，订阅不能赋予控制权。时间戳用于排除服务前排队的旧帧。
        if not status['connected'] or status['stop_latched'] or status['stopping']:
            phase = 'blocked'
        elif status['home_active']:
            phase = 'home'
        elif (status['enabled'] and status['drive_enabled'] and status['keyboard_confirmed']
              and status['frame_confirmed'] and status['control_mode'] == 3
              and not status['recovering'] and not status['upper_escape_phase']):
            phase = 'manual'
        elif not (status['enabled'] or status['drive_enabled'] or status['recovering']
                  or status['upper_escape_phase']):
            # LB 后的实际速度可能尚未稳定。底盘授权保持，底盘后端仍按实测速度互锁。
            phase = 'settling' if status['busy'] else 'idle'
        else:
            phase = 'other'
        self.manual_pub.publish(String(data='{} {} {} {:.6f} {}'.format(
            self.session_id, phase, int(not status['home_interlock']), time.time(),
            status['home_interlock'] or status['message'])))
        self.busy_pub.publish(Bool(data=status['busy']))
        self.base_permission_pub.publish(Bool(data=base_permitted))
        self.base_permit_pub.publish(UInt64(data=self.base_permit_id(status)))
        if status['base_speed_violation']:
            rospy.logwarn_throttle(1.0, 'Chassis moving/requested while lift is decelerating above 100rpm. Base must honor permission.')
        if status['position_mm'] is not None:
            self.height_pub.publish(Float64(data=status['position_mm']))
        if status['top_height_m'] is not None:
            self.top_height_pub.publish(Float64(data=status['top_height_m']))

    def run(self):
        # 用单调墙钟,不依赖ROS /clock;仿真时钟暂停不能让通信监督虚假续期.
        while not rospy.is_shutdown():
            started = time.monotonic()
            with self.action_lock:
                self.poll_once()
                self.publish()
            time.sleep(max(0, 1 / self.poll_hz - (time.monotonic() - started)))

    def poll_once(self):
        """单次反馈循环；CAN失效时退避探测，保留ROS/底盘互锁，不反复重启整栈。"""
        axis = self.axis
        if not axis.sdo.poisoned:
            try:
                axis.poll()
                if self.tablet_op:
                    if not axis.armed or axis.latched or (self.tablet_kind == 'target' and not axis.busy):
                        self.tablet_op = None
                    elif (self.tablet_permit.snapshot()[0] != self.tablet_grant
                          or time.monotonic()-self.tablet_stamp > .35 or self.parking.reason()
                          or (self.tablet_kind != 'target' and not axis.key_direction)):
                        self.end_tablet()
            except (CanError, OSError, LiftError) as exc:
                axis.fail(exc)
                rospy.logerr_throttle(2.0, 'Lift stopped/locked: %s', exc)
            if not axis.sdo.poisoned:
                return
        now = time.monotonic()
        self.tablet_op = None
        if self.can_recovery_state == 'online':
            axis.fail(CanError(axis.sdo.poison_reason or 'CAN session invalid'))
            self.base_motion_requested = self.base_auto_hold = False
            self.base_request_id = 0
            self.base_request_time = self.joy_lease_at = None
            self.can_recovery_attempts = 0
            self.can_recovery_detail = axis.last_can_error
            self.can_recovery_state = 'waiting' if axis.sdo.reconnectable else 'protocol_blocked'
            self.can_retry_at = now + 1 if axis.sdo.reconnectable else None
            record('can_lost', session_id=self.session_id, error=axis.last_can_error,
                   recovery_state=self.can_recovery_state)
        if self.can_retry_at is None or now < self.can_retry_at:
            return
        self.can_recovery_attempts += 1
        try:
            axis.reconnect_can()
        except (CanError, OSError, LiftError) as exc:
            self.can_recovery_detail = str(exc)
            delay = min(30, 2 ** min(self.can_recovery_attempts, 5))
            self.can_retry_at = time.monotonic() + delay
            record('can_reconnect_failed', session_id=self.session_id, attempt=self.can_recovery_attempts,
                   error=str(exc), retry_s=delay)
            rospy.logwarn('CAN reconnect attempt %d failed: %s; retry in %ds',
                          self.can_recovery_attempts, exc, delay)
            return
        previous = self.session_id
        self.session_id = uuid.uuid4().hex
        self.home_id = self.interrupted_home_id = None
        self.joy_owned_home = False
        self.base_motion_requested = self.base_auto_hold = False
        self.base_request_id = 0
        self.base_request_time = self.joy_lease_at = None
        self.can_retry_at = None
        self.can_recovery_state = 'online'
        self.can_recovery_detail = axis.last_error
        record('can_reconnected', session_id=self.session_id, previous_session_id=previous,
               attempt=self.can_recovery_attempts, statusword=axis.word,
               position=axis.position, error_status=axis.error_status, error_status2=axis.error_status2)
        rospy.logwarn('CAN session recovered. New session %s; inspect feedback and re-arm explicitly.', self.session_id)

    def shutdown(self):
        """防止ROS重复调用退出回调;退出前请求停机并释放CAN资源.

        停机只有SDO回执,不等于电机已停稳;回执缺失时明确记录,由兜底和驱动器监督接管.
        """
        with self.action_lock:
            if not self.closing:
                self.closing = True
                self.axis.close()
                if self.axis.took_control and not self.axis.stop_confirmed:
                    rospy.logerr('Stop NOT acknowledged during shutdown (or nothing to stop); '
                                 'failsafe at exit and drive-side supervision are the backstop.')

    def failsafe_shutdown(self):
        """atexit最后手段:崩溃绕过了正常shutdown时,仍清零60FF并关断驱动器.

        只对已接管驱动器的会话生效;close已确认停机后不再重复写.
        覆盖不到SIGKILL/os._exit/断电/未处理信号——那些路径没有Python清理机会,
        只能靠驱动器自身节点保护(名义200ms x 3,未实测端到端时间)与机械保持.
        """
        try:
            self.axis.failsafe_halt()
        except Exception:
            pass


def main():
    rospy.init_node('lift')
    node = None
    try:
        node = LiftNode()
        record('session', session_id=node.session_id, simulate=node.simulate)
        node.run()
    except (CanError, OSError, LiftError, ValueError) as exc:
        rospy.logfatal('Lift %s failed: %s', 'startup' if node is None else 'runtime', exc)
        raise SystemExit(1)
    finally:
        # 正常/可处理异常退出都走同一幂等清理;清理失败不覆盖原始异常.
        if node is not None:
            try:
                node.shutdown()
            except Exception as cleanup_exc:
                record('cleanup_failure', error=str(cleanup_exc))
                rospy.logerr('Lift cleanup failed during exit: %s', cleanup_exc)


if __name__ == '__main__':
    run_traced(main)
