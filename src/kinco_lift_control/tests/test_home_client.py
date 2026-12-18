"""ROS依赖用既有桩替代;验证收回客户端回执、反馈完成和断更停止,不接CAN."""
import json
import sys
import time
import types
import unittest
from unittest.mock import Mock, patch
import test_ros_wiring as wiring


class HomeClientTests(unittest.TestCase):
    def setUp(self):
        modules, self.ros, self.proxies = wiring.ros_stubs({})
        modules['rosnode'] = types.ModuleType('rosnode')
        self.ros.wait_for_service = Mock()
        self.ros.is_shutdown = Mock(return_value=False)
        self.modules = patch.dict(sys.modules, modules)
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.module = wiring.load_script('quick_home')

    def client(self):
        self.assertTrue(callable(getattr(self.module, 'HomeClient', None)),
                        'quick_home must be a ROS service client, not another CAN controller.')
        return self.module.HomeClient()

    def state(self, client, **updates):
        state = dict(connected=True, error_status=0, error_status2=0, stop_latched=False,
                     lower_limit=False, upper_limit=False, busy=False, enabled=False,
                     frame_confirmed=True, recovering=False)
        state.update(updates)
        for _ in range(2):
            client.status_cb(wiring.Message(json.dumps(state)))
        # 模拟下一拍到达，避免Windows时钟粒度让无等待桩产生同一时间戳。
        client.status_time = time.monotonic() + 0.001

    def test_read_only_check_never_opens_service_clients(self):
        self.ros.get_param = lambda name, default: True if name == '~check_only' else default
        client = self.client()
        self.state(client, drive_enabled=False, session_id='live', home_interlock='', velocity_rpm=.1)
        self.assertEqual(client.run(), 0)
        self.state(client, home_interlock='Not parked')
        self.assertEqual(client.run(), 1)
        self.assertEqual(self.proxies, {})
        self.ros.wait_for_service.assert_not_called()

    def test_latched_status_alone_never_starts_home(self):
        client = self.client()
        self.state(client)
        client.status_count = 1
        with patch.object(self.module.time, 'monotonic', side_effect=[0., 4.]):
            self.assertEqual(client.run(), 1)
        self.proxies['/lift/home_to_lower_limit'].assert_not_called()

    def test_service_acceptance_is_not_completion(self):
        client = self.client()
        self.state(client)
        def accepted():
            self.state(client, busy=True, enabled=True, recovering=True)
            return wiring.Response()
        self.proxies['/lift/home_to_lower_limit'].side_effect = accepted
        with patch.object(self.module.time, 'sleep', side_effect=lambda _: self.state(client, lower_limit=True)):
            self.assertEqual(client.run(), 0)
        self.proxies['/lift/stop'].assert_not_called()

    def test_stale_feedback_after_acceptance_requests_stop(self):
        client = self.client()
        self.state(client)
        def accepted():
            client.status_time = time.monotonic() - 2
            return wiring.Response()
        self.proxies['/lift/home_to_lower_limit'].side_effect = accepted
        self.assertEqual(client.run(), 1)
        self.proxies['/lift/stop'].assert_called_once()

    def test_unknown_midair_frame_never_reanchors_or_starts(self):
        client = self.client()
        self.state(client, frame_confirmed=False, position_counts=1467307)
        self.assertEqual(client.run(), 1)
        for name in ('home_to_lower_limit', 'reference_here', 'keyboard_stop', 'enable', 'stop'):
            self.proxies['/lift/' + name].assert_not_called()

    def test_one_launch_automatically_halts_disables_and_homes(self):
        client = self.client()
        self.state(client, enabled=True, busy=True)
        order = []
        for name in ('keyboard_stop', 'enable', 'home_to_lower_limit'):
            self.proxies['/lift/' + name].side_effect = lambda *_, n=name: (order.append(n) or wiring.Response())
        frames = iter([dict(enabled=True, busy=False), {}, dict(lower_limit=True)])
        with patch.object(self.module.time, 'sleep', side_effect=lambda _: self.state(client, **next(frames))):
            self.assertEqual(client.run(), 0)
        self.assertEqual(order, ['keyboard_stop', 'enable', 'home_to_lower_limit'])
        self.proxies['/lift/enable'].assert_called_once_with(False)
        self.proxies['/lift/stop'].assert_not_called()

    def test_lower_switch_can_automatically_verify_reference(self):
        client = self.client()
        self.state(client, frame_confirmed=False, lower_limit=True)
        with patch.object(self.module.time, 'sleep', side_effect=lambda _: self.state(client, lower_limit=True)):
            self.assertEqual(client.run(), 0)
        self.proxies['/lift/reference_here'].assert_called_once()
        self.proxies['/lift/keyboard_stop'].assert_not_called()

    def test_auto_preparation_timeout_stops_without_starting_descent(self):
        client = self.client()
        now = [10.]
        def moving(_):
            now[0] += .1
            self.state(client, enabled=True, busy=True)
        with patch.object(self.module.time, 'monotonic', side_effect=lambda: now[0]), \
                patch.object(self.module.time, 'sleep', side_effect=moving):
            self.state(client, enabled=True, busy=True)
            self.assertEqual(client.run(), 1)
        self.proxies['/lift/home_to_lower_limit'].assert_not_called()
        self.proxies['/lift/stop'].assert_called_once()

    def test_old_idle_frame_after_acceptance_waits_for_start(self):
        client = self.client()
        self.state(client)
        frames = iter([{}, {}, dict(recovering=True, enabled=True, busy=True), dict(lower_limit=True)])
        with patch.object(self.module.time, 'sleep', side_effect=lambda _: self.state(client, **next(frames))):
            self.assertEqual(client.run(), 0)
        self.proxies['/lift/stop'].assert_not_called()

    def test_recovery_disappearing_after_start_requests_stop(self):
        client = self.client()
        self.state(client)
        frames = iter([dict(recovering=True, enabled=True, busy=True), {}])
        with patch.object(self.module.time, 'sleep', side_effect=lambda _: self.state(client, **next(frames))):
            self.assertEqual(client.run(), 1)
        self.proxies['/lift/stop'].assert_called_once()

    def test_accepted_but_never_started_times_out_and_stops(self):
        client = self.client()
        now = [10.]
        def next_idle(_):
            now[0] += .1
            self.state(client)
        with patch.object(self.module.time, 'monotonic', side_effect=lambda: now[0]), \
                patch.object(self.module.time, 'sleep', side_effect=next_idle):
            self.state(client)
            self.assertEqual(client.run(), 1)
        self.assertLess(now[0], 16)
        self.proxies['/lift/stop'].assert_called_once()

    def test_fault_during_start_grace_stops_immediately(self):
        client = self.client()
        self.state(client)
        with patch.object(self.module.time, 'sleep', side_effect=lambda _: self.state(client, error_status=4)) as sleeper:
            self.assertEqual(client.run(), 1)
        self.assertEqual(sleeper.call_count, 1)
        self.proxies['/lift/stop'].assert_called_once()

    def test_restart_at_lower_limit_is_not_completion(self):
        client = self.client()
        self.state(client, session_id='old')
        with patch.object(self.module.time, 'sleep',
                          side_effect=lambda _: self.state(client, session_id='new', lower_limit=True)):
            self.assertEqual(client.run(), 1)
        self.proxies['/lift/stop'].assert_called_once()

    def test_explicit_rejection_is_not_success_or_an_extra_stop(self):
        client = self.client()
        self.state(client)
        self.proxies['/lift/home_to_lower_limit'].return_value = wiring.Response(False, 'Motion locked')
        self.assertEqual(client.run(), 1)
        self.proxies['/lift/stop'].assert_not_called()

    def test_shutdown_before_request_never_starts_motion(self):
        client = self.client()
        self.state(client)
        self.ros.is_shutdown.return_value = True
        self.assertEqual(client.run(), 1)
        self.proxies['/lift/home_to_lower_limit'].assert_not_called()
