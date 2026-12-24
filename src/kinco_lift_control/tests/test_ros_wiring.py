"""ROS适配层桩测试:验证接口连接,不代表真实ROS/catkin测试通过."""
import importlib.util
import json
import pathlib
import sys
import types
import unittest
from unittest.mock import Mock, patch

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))


class Message:
    def __init__(self, data=None):
        self.data = data


class Response:
    def __init__(self, success=True, message='ok'):
        self.success, self.message = success, message
        self.accepted = success


def ros_stubs(params):
    rospy = types.ModuleType('rospy')
    rospy.get_param = lambda name, default=None: params if name == '~' else params.get(name[1:], default)
    for name in ('Publisher', 'Subscriber', 'Service', 'on_shutdown', 'logwarn', 'loginfo',
                 'logwarn_throttle', 'logerr', 'logfatal', 'logerr_throttle'):
        setattr(rospy, name, Mock())
    rospy.Publisher.side_effect = lambda *args, **kwargs: Mock()
    rospy.ServiceException = rospy.ROSException = RuntimeError
    proxies = {}
    def proxy(name, service):
        proxies[name] = Mock(return_value=Response())
        return proxies[name]
    rospy.ServiceProxy = proxy
    modules = {'rospy': rospy}
    groups = {
        'geometry_msgs.msg': ['Twist'], 'nav_msgs.msg': ['Odometry'],
        'std_msgs.msg': ['Bool', 'Float64', 'Int8', 'String', 'UInt64', 'Time'],
        'std_srvs.srv': ['SetBool', 'SetBoolResponse', 'Trigger', 'TriggerResponse'],
        'kinco_lift_control.srv': ['MoveLift', 'MoveLiftResponse', 'JogLift', 'JogLiftResponse',
                                 'MoveTopHeight', 'MoveTopHeightResponse',
                                 'UpdateSpeedZones', 'UpdateSpeedZonesResponse', 'TabletLift', 'TabletLiftResponse'],
    }
    for module_name, names in groups.items():
        parent_name = module_name.split('.')[0]
        modules.setdefault(parent_name, types.ModuleType(parent_name))
        module = types.ModuleType(module_name)
        for name in names:
            setattr(module, name, Response if name.endswith('Response') else Message)
        modules[module_name] = module
    # dynamic_reconfigure服务端与catkin生成的cfg模块;桩只要求可实例化,不触发回调.
    dyn = types.ModuleType('dynamic_reconfigure.server')
    dyn.Server = Mock()
    modules['dynamic_reconfigure'] = types.ModuleType('dynamic_reconfigure')
    modules['dynamic_reconfigure.server'] = dyn
    cfg = types.ModuleType('kinco_lift_control.cfg')
    cfg.LiftSpeedZonesConfig = cfg.BaseSpeedConfig = type('Config', (), {})
    modules['kinco_lift_control.cfg'] = cfg
    return modules, rospy, proxies


def load_script(name):
    spec = importlib.util.spec_from_file_location('test_' + name, ROOT / 'scripts' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def grant_keyboard(node, stamp=1000000000, age=0):
    msg = Message(Mock())
    msg.data.to_nsec.return_value = stamp
    node.permit.ros.Time = Mock()
    node.permit.ros.Time.now.return_value.to_nsec.return_value = stamp + age
    node.permit.receive(msg)


class NodeWiringTests(unittest.TestCase):
    def setUp(self):
        params = dict(simulate=True, require_base_stationary=False, motion_enabled=True,
                      commissioning_confirmed=True, drive_limits_verified=True,
                      keyboard_control_enabled=True, encoder_counts_per_rev=65536,
                      mm_per_motor_rev=2.25, travel_mm=0, max_motor_rpm=1000,
                      max_speed_mm_s=37.5)
        modules, self.ros, _ = ros_stubs(params)
        self.module_patch = patch.dict(sys.modules, modules)
        self.module_patch.start()
        self.node = load_script('lift_node').LiftNode()

    def tearDown(self):
        self.node.shutdown()
        self.module_patch.stop()

    def tablet(self, command, **changes):
        import time
        time.sleep(.02)  # distinct arrivals even with coarse Windows monotonic ticks
        permit = self.node.tablet_permit
        permit.ros.Time = Mock()
        stamp = time.monotonic_ns()
        permit.ros.Time.now.return_value.to_nsec.return_value = stamp
        permit.receive(types.SimpleNamespace(data=types.SimpleNamespace(to_nsec=lambda: stamp)))
        args = dict(operation='a1', session_id=self.node.session_id, command=command,
                    sent=time.monotonic(), height_mm=100, speed_mm_s=10)
        args.update(changes)
        return self.node.tablet(types.SimpleNamespace(**args))

    def test_tablet_manual_cannot_replay_after_takeover(self):
        n = self.node
        self.assertFalse(self.tablet('manual', sent=0).success)
        self.assertFalse(self.tablet('manual', session_id='old').success)
        self.assertTrue(self.tablet('manual').success)
        self.assertTrue(self.tablet('up').success)
        self.assertGreater(n.axis.command_rpm, 0)
        n.keyboard_cb(Message(0))
        self.assertGreater(n.axis.command_rpm, 0)
        n.manual_takeover(None)
        self.assertEqual(n.axis.command_rpm, 0)
        self.assertIsNone(n.tablet_op)
        self.assertFalse(self.tablet('up').success)
        self.assertTrue(n.axis.armed)

    def test_tablet_position_halts_if_browser_or_server_dies(self):
        n = self.node
        n.cfg.travel = 4190
        self.assertTrue(self.tablet('position').success)
        self.assertFalse(self.tablet('target', height_mm=5000).success)
        reply = self.tablet('target')
        self.assertTrue(reply.success, reply.message)
        self.assertAlmostEqual(n.axis.target_mm, 100, places=4)
        n.tablet_stamp -= .5
        n.poll_once()
        self.assertIsNone(n.tablet_op)
        self.assertTrue(n.axis.position_halted)
        self.assertIsNone(n.axis.target_mm)

    def test_tablet_lift_stops_on_centered_gamepad_connection(self):
        n = self.node
        self.assertTrue(self.tablet('manual').success)
        self.assertTrue(self.tablet('up').success)
        n.tablet_permit.receive(types.SimpleNamespace(data=types.SimpleNamespace(to_nsec=lambda: 0)))
        n.poll_once()
        self.assertIsNone(n.tablet_op)
        self.assertEqual(n.axis.command_rpm, 0)
        self.assertTrue(n.axis.armed)

    def test_tablet_manual_watchdog_cannot_be_revived_by_late_pulse(self):
        import time
        n = self.node
        self.assertTrue(self.tablet('manual').success)
        self.assertTrue(self.tablet('up').success)
        n.tablet_stamp -= .5
        n.tablet_pulse(Message(json.dumps(dict(op='a1', kind='up', at=time.monotonic()))))
        n.poll_once()
        self.assertIsNone(n.tablet_op)
        self.assertEqual(n.axis.command_rpm, 0)

    def test_new_interfaces_registered(self):
        names = [call.args[0] for call in self.ros.Service.call_args_list]
        self.assertIn('~enable_keyboard', names)
        self.assertIn('~confirm_keyboard_coordinates', names)
        self.assertIn('~keyboard_stop', names)
        self.assertIn('~recover_to_lower_limit', names)
        self.assertIn('~escape_upper_limit', names)
        self.assertIn('~reference_from_frame', names)
        topics = [call.args[0] for call in self.ros.Subscriber.call_args_list]
        self.assertIn('~keyboard_command', topics)

    def test_ros_service_and_topic_to_controller(self):
        self.assertTrue(self.node.confirm_keyboard(None).success)
        self.assertTrue(self.node.enable_keyboard(Message(True)).success)
        self.node.keyboard_cb(Message(0))
        self.node.keyboard_cb(Message(1))
        self.assertEqual(self.node.axis.command_rpm, 1000)
        self.assertTrue(self.node.keyboard_stop(None).success)
        self.assertEqual(self.node.axis.command_rpm, 0)
        self.assertTrue(self.node.axis.armed)

    def test_rb_move_lb_rb_inside_lower_tolerance_preserves_directional_stop(self):
        n = self.node
        a = n.axis
        bus = a.sdo.transport
        self.assertTrue(n.prepare_manual(None).success)
        n.keyboard_cb(Message(0))
        n.keyboard_cb(Message(1))
        self.assertGreater(a.command_rpm, 0)
        bus.position = a.cfg.zones.lower + 9000
        self.assertTrue(n.keyboard_stop(None).success)
        self.assertTrue(n.enable_keyboard(Message(False)).success)
        self.assertFalse(bus.enabled)
        self.assertFalse(a._limits()[0])
        reply = n.prepare_manual(None)
        self.assertTrue(reply.success, reply.message)
        self.assertTrue(bus.enabled)
        self.assertEqual(a.reference, a.cfg.zones.lower)
        n.keyboard_cb(Message(0))
        n.keyboard_cb(Message(-1))
        self.assertEqual(a.command_rpm, 0)
        n.keyboard_cb(Message(0))
        n.keyboard_cb(Message(1))
        self.assertGreater(a.command_rpm, 0)

    def test_rb_retry_after_failed_disable_never_cycles_drive(self):
        n = self.node
        a = self._stopping_keyboard()
        with patch.object(a, 'disable', side_effect=load_script('lift_node').LiftReject('refused')):
            self.assertFalse(n.enable_keyboard(Message(False)).success)
        self.assertTrue(a.armed)
        with patch.object(a, '_enable_drive') as enable, patch.object(a, 'disable') as disable:
            for _ in range(2):
                reply = n.prepare_manual(None)
                self.assertTrue(reply.success, reply.message)
                self.assertTrue(a.armed and a.word & 4)
                self.assertEqual(a.command_rpm, 0)
            enable.assert_not_called()
            disable.assert_not_called()
        n.publish()
        self.assertIn(n.session_id + ' manual 1 ', n.manual_pub.publish.call_args.args[0].data)

    def test_lb_trailing_zero_with_nonzero_feedback_does_not_create_position_task(self):
        n = self.node
        a = self._stopping_keyboard()
        self.assertTrue(n.enable_keyboard(Message(False)).success)
        original = a.sdo.read
        with patch.object(a.sdo, 'read', side_effect=lambda index, *args, **kw:
                          a.cfg.velocity_raw(2) if index == 0x606C else original(index, *args, **kw)):
            a.poll()
            n.keyboard_cb(Message(0))
            self.assertFalse(a.armed or a.busy)
            self.assertIsNone(a.target)
            self.assertTrue(a.poll()['busy'])  # 对外仍明确反馈未停稳。
            self.assertFalse(n.enable_keyboard(Message(False)).success)
        self.assertFalse(a.poll()['busy'])
        self.assertTrue(n.prepare_manual(None).success)

    def test_invalid_position_task_locks_instead_of_uncaught_typeerror(self):
        n = self.node
        n.axis.busy = True
        self.assertIsNone(n.axis.target)
        self.ros.is_shutdown = Mock(side_effect=[False, True])
        n.run()
        self.assertTrue(n.axis.latched)
        self.assertIn('Inconsistent position task', n.axis.last_error)

    def test_rb_rejects_unknown_midair_and_restarts_at_verified_lower(self):
        n = self.node
        bus = n.axis.sdo.transport
        bus.position += 9000
        reply = n.prepare_manual(None)
        self.assertFalse(reply.success)
        for token in ('核验', 'counts=', 'lower limit', 'session=', 'SW='):
            self.assertIn(token, reply.message)
        self.assertFalse(bus.enabled)
        bus.position = bus.lower_counts
        self.assertTrue(n.prepare_manual(None).success)

    def test_rb_rejects_unowned_enable_fault_and_mismatched_switch(self):
        n = self.node
        bus = n.axis.sdo.transport
        bus.od[(0x6041, 0)][2] = 0x37
        self.assertIn('outside this session', n.prepare_manual(None).message)
        bus.od[(0x6041, 0)][2] = 0x31
        bus.lower_counts += 60000
        bus.position = bus.lower_counts
        self.assertIn('delta=60000', n.prepare_manual(None).message)
        bus.od[(0x2601, 0)][2] = 4
        reply = n.prepare_manual(None)
        self.assertFalse(reply.success)
        self.assertIn('0x0004', reply.message)
        self.assertEqual(bus.od[(0x2601, 0)][2], 4)
        self.assertFalse(bus.enabled)

    def _stopping_keyboard(self):
        self.assertTrue(self.node.confirm_keyboard(None).success)
        self.assertTrue(self.node.enable_keyboard(Message(True)).success)
        self.assertTrue(self.node.keyboard_stop(None).success)
        return self.node.axis

    def test_lb_waits_for_measured_standstill_then_allows_rb(self):
        axis = self._stopping_keyboard()
        original = axis.poll
        def decelerating():
            original()
            axis.busy = True
        polls = iter([decelerating, original, original])
        with patch.object(axis, 'poll', side_effect=lambda: next(polls)()) as poll:
            response = self.node.enable_keyboard(Message(False))
        self.assertTrue(response.success, response.message)
        self.assertEqual(poll.call_count, 3)
        self.assertFalse(axis.armed)
        self.assertTrue(self.node.confirm_keyboard(None).success)
        self.assertTrue(self.node.enable_keyboard(Message(True)).success)

    def test_lb_timeout_does_not_force_disable(self):
        axis = self._stopping_keyboard()
        axis.busy = True
        with patch.object(axis, 'poll'), patch.object(axis, 'disable') as disable:
            response = self.node.enable_keyboard(Message(False))
        self.assertFalse(response.success)
        self.assertIn('Standstill', response.message)
        disable.assert_not_called()
        self.assertTrue(axis.armed)

    def test_new_direction_cancels_pending_lb_even_after_release(self):
        axis = self._stopping_keyboard()
        axis.busy = True
        def next_command(_):
            self.node.keyboard_cb(Message(1))
            self.node.keyboard_cb(Message(0))
        with patch.object(axis, 'poll'), patch.object(axis, 'disable') as disable, \
                patch('time.sleep', side_effect=next_command):
            response = self.node.enable_keyboard(Message(False))
        self.assertFalse(response.success)
        self.assertIn('cancelled', response.message)
        disable.assert_not_called()

    def test_status_contains_keyboard_and_duty_fields(self):
        self.node.axis.poll()
        self.node.publish()
        payload = self.node.status_pub.publish.call_args.args[0].data
        state = json.loads(payload)
        self.assertTrue(state['simulate'])
        self.assertEqual(state['startup_counts'], state['position_counts'])
        self.assertEqual(state['session_id'], self.node.session_id)
        self.assertFalse(state['drive_enabled'])
        self.assertEqual(state['velocity_rpm'], 0)
        self.assertIn('commanded_rpm', state)
        self.assertIn('motion_budget_remaining_s', state)

    def test_top_height_service_registered_and_converts_metres(self):
        names = [call.args[0] for call in self.ros.Service.call_args_list]
        self.assertIn('~move_top_height', names)
        self.node.cfg.initial_top_height = 0.8
        self.node.cfg.travel = 4190
        self.assertTrue(self.node.enable(Message(True)).success)
        self.assertTrue(self.node.reference(None).success)
        response = self.node.move_top_height(types.SimpleNamespace(target_height_m=1.1))
        self.assertTrue(response.accepted)
        self.assertAlmostEqual(self.node.axis.target_mm, 300, places=4)

    def test_top_height_missing_is_explicitly_rejected(self):
        response = self.node.move_top_height(types.SimpleNamespace(target_height_m=1.1))
        self.assertFalse(response.accepted)
        self.assertIn('initial_top_height_m', response.message)

    def test_nonzero_base_command_caps_keyboard_before_actual_odometry_moves(self):
        self.node.parking.required = True
        self.node.parking.odometry(0, 0, 0)
        self.node.parking.stationary_since -= 2
        self.node.confirm_keyboard(None)
        self.node.enable_keyboard(Message(True))
        self.node.keyboard_cb(Message(0))
        self.node.keyboard_cb(Message(1))
        self.assertEqual(self.node.axis.command_rpm, 1000)
        command = types.SimpleNamespace(linear=types.SimpleNamespace(x=0.1, y=0),
                                        angular=types.SimpleNamespace(z=0))
        self.node.cmd_cb(command)
        self.assertEqual(self.node.axis.command_rpm, 100)
        self.assertTrue(self.node.axis.armed)

    def test_base_request_waits_for_measured_speed_and_does_not_clear_cap(self):
        self.node.confirm_keyboard(None)
        self.node.enable_keyboard(Message(True))
        self.node.keyboard_cb(Message(0))
        self.node.keyboard_cb(Message(1))
        self.node.axis.velocity = self.node.cfg.velocity_raw(1000)
        with patch.object(self.node.axis, 'poll', side_effect=self.node.axis.status):
            response = self.node.request_base_motion(Message(True))
            self.assertFalse(response.success)
            self.assertTrue(self.node.base_motion_requested)
            self.assertEqual(self.node.axis.command_rpm, 100)
            self.node.axis.velocity = self.node.cfg.velocity_raw(100)
            self.assertTrue(self.node.request_base_motion(Message(True)).success)
        self.node.publish()
        self.assertTrue(self.node.base_permission_pub.publish.call_args.args[0].data)

    def test_new_top_height_topic_is_not_published_until_configured(self):
        self.node.axis.poll()
        self.node.publish()
        self.node.top_height_pub.publish.assert_not_called()
        self.node.cfg.initial_top_height = 0.8
        self.node.confirm_keyboard(None)
        self.node.publish()
        self.assertAlmostEqual(self.node.top_height_pub.publish.call_args.args[0].data, 0.8)

    def test_unhealthy_base_still_fault_latches(self):
        self.node.parking.required = True
        self.node.parking.odometry(0, 0, 0)
        self.node.parking.stationary_since -= 2
        self.node.confirm_keyboard(None)
        self.node.enable_keyboard(Message(True))
        self.node.parking.odom_time -= 10
        self.node._run(self.node.axis.apply_speed_limits)
        self.assertTrue(self.node.axis.latched)
        self.assertFalse(self.node.axis.armed)

    def test_invalid_direction_stops_enabled_axis(self):
        self.node.confirm_keyboard(None)
        self.node.enable_keyboard(Message(True))
        self.node.keyboard_cb(Message(2))
        self.assertTrue(self.node.axis.latched)
        self.assertFalse(self.node.axis.armed)

    def test_service_validation_rejection_does_not_latch(self):
        """重复使能是纯校验拒绝:返回False但不锁存不清参考;回归2026-11-02连锁锁存."""
        self.node.confirm_keyboard(None)
        self.node.enable_keyboard(Message(True))
        reply = self.node.enable_keyboard(Message(True))
        self.assertFalse(reply.success)
        self.assertIn('Already enabled', reply.message)
        self.assertFalse(self.node.axis.latched)
        self.assertTrue(self.node.axis.armed)
        self.assertTrue(self.node.axis.frame_confirmed)


class KeyboardClientTests(unittest.TestCase):
    def setUp(self):
        modules, self.ros, self.proxies = ros_stubs({})
        self.module_patch = patch.dict(sys.modules, modules)
        self.module_patch.start()
        self.client = load_script('lift_keyboard').LiftKeyboard()
        grant_keyboard(self.client)

    def tearDown(self):
        self.module_patch.stop()

    def status(self, **updates):
        data = dict(enabled=True, control_mode=3, stop_latched=False)
        data.update(updates)
        self.client.status_cb(Message(json.dumps(data)))

    def test_startup_never_enables(self):
        self.assertFalse(self.proxies['/lift/enable_keyboard'].called)
        self.assertFalse(self.proxies['/lift/confirm_keyboard_coordinates'].called)

    def test_idle_keyboard_does_not_cancel_supervised_home(self):
        self.status(enabled=False)
        self.client.publish_current()
        self.status(recovering=True)
        self.client.publish_current()
        self.client.pub.publish.assert_not_called()
        self.client.action('stop')
        self.client.halt.assert_called_once_with()

    def test_quick_home_explains_each_blocker(self):
        check = load_script('quick_home').HomeClient.check_ready
        ready = dict(enabled=False, busy=False, frame_confirmed=True)
        check(ready)
        for field in ready:
            with self.assertRaisesRegex(RuntimeError, field):
                check(dict(ready, **{field: not ready[field]}))
        with self.assertRaisesRegex(RuntimeError, '1467307'):
            check(dict(ready, frame_confirmed=False, position_counts=1467307))

    def test_arrows_require_fresh_enabled_mode(self):
        self.client.action('up')
        self.assertEqual(self.client.direction, 0)
        self.status()
        self.client.action('up')
        self.assertEqual(self.client.direction, 1)
        self.client.action('down')
        self.assertEqual(self.client.direction, -1)
        self.client.status_time -= 1
        self.client.action('up')
        self.assertEqual(self.client.direction, 0)

    def test_revoke_during_resume_prevents_second_service(self):
        self.status(enabled=False)
        def revoke():
            grant_keyboard(self.client, 0)
            return Response()
        self.client.reanchor.side_effect = revoke
        self.client.action('resume')
        self.client.confirm.assert_not_called()
        self.client.pub.publish.reset_mock()
        self.client.publish_current()
        self.client.pub.publish.assert_not_called()

    def test_enable_and_confirmation_are_explicit(self):
        self.status(enabled=False)
        self.client.action('confirm')
        self.proxies['/lift/confirm_keyboard_coordinates'].assert_called_once_with()
        self.client.action('enable')
        self.proxies['/lift/enable_keyboard'].assert_called_once_with(True)

    def test_space_and_quit_send_neutral(self):
        self.status()
        self.client.action('up')
        self.client.action('stop')
        self.assertEqual(self.client.direction, 0)
        self.proxies['/lift/keyboard_stop'].assert_called_once_with()
        self.assertFalse(self.client.action('quit'))
        self.assertEqual(self.client.pub.publish.call_args.args[0].data, 0)

    def test_stale_or_faulted_status_cannot_drive(self):
        self.status(stop_latched=True)
        self.client.action('up')
        self.assertEqual(self.client.direction, 0)
        self.status(control_mode=1)
        self.client.action('down')
        self.assertEqual(self.client.direction, 0)

    def test_release_timeout_publishes_zero_without_real_keyup(self):
        self.status()
        self.client.action('up')
        self.client.publish_current()
        self.assertEqual(self.client.pub.publish.call_args.args[0].data, 1)
        self.client.last_arrow -= 1
        self.client.publish_current()
        self.assertEqual(self.client.pub.publish.call_args.args[0].data, 0)

    def test_status_loss_sends_zero_and_fresh_status_alone_does_not_resume(self):
        self.status()
        self.client.action('up')
        self.client.status_time -= 1
        self.client.publish_current()
        self.assertEqual(self.client.direction, 0)
        self.status()
        self.client.publish_current()
        self.assertEqual(self.client.pub.publish.call_args.args[0].data, 0)


if __name__ == '__main__':
    unittest.main()
