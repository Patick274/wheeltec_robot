"""ROS dynamic_reconfigure Server在构造时传入dict并立即回调,不能仅用空Mock."""
import sys
import types
import unittest
from unittest.mock import Mock, patch
import test_ros_wiring as wiring


class DynamicConfigTests(unittest.TestCase):
    def setUp(self):
        params = dict(simulate=True, require_base_feedback=False, motion_enabled=False,
                      keyboard_control_enabled=True, encoder_counts_per_rev=65536,
                      mm_per_motor_rev=2.25, max_motor_rpm=1000, max_speed_mm_s=37.5)
        self.modules, self.ros, _ = wiring.ros_stubs(params)
        rospkg = types.ModuleType('rospkg')
        rospkg.RosPack = Mock()
        rospkg.ResourceNotFound = RuntimeError
        rospkg.RosPack.return_value.get_path.return_value = str(wiring.ROOT.parent / 'all_control_command')
        self.modules['rospkg'] = rospkg
        self.ros.set_param = Mock()
        self.patch = patch.dict(sys.modules, self.modules)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.configs = []
        def server(config_type, callback, namespace='~'):
            config = callback({}, -1)
            self.assertIsInstance(config, dict)
            self.configs.append(config)
            return Mock()
        self.modules['dynamic_reconfigure.server'].Server.side_effect = server

    def test_lift_initial_callback_accepts_real_dict_contract(self):
        module = wiring.load_script('lift_node')
        node = module.LiftNode.__new__(module.LiftNode)
        try:
            try:
                node.__init__()
            except AttributeError as exc:
                self.fail('dynamic_reconfigure startup callback must accept dict: ' + str(exc))
            self.assertEqual(self.configs[0]['cruise_rpm'], node.cfg.zones.fast)
            config = dict(self.configs[0], cruise_rpm=200, approach_rpm=80)
            node._persist_zones = Mock()
            self.assertEqual(node.dyn_zones_cb(config, 0)['cruise_rpm'], 200)
            self.assertEqual(node.cfg.zones.fast, 200)
        finally:
            if hasattr(node, 'axis'):
                node.axis.close()

    def test_base_initial_callback_accepts_real_dict_contract(self):
        module = wiring.load_script('combined_keyboard')
        try:
            node = module.CombinedKeyboard()
        except AttributeError as exc:
            self.fail('dynamic_reconfigure startup callback must accept dict: ' + str(exc))
        self.assertEqual(self.configs[0]['base_linear_speed'], 0.15)
        self.assertEqual(self.configs[0]['base_angular_speed'], 0.25)

    def test_base_speed_bounds_and_invalid_reconfigure(self):
        node = wiring.load_script('combined_keyboard').CombinedKeyboard()
        wiring.grant_keyboard(node)
        for _ in range(35):
            node.action(('speed', 1.1))
        self.assertEqual((node.speed, node.turn), (1.0, 2.0))
        node.dyn_base_cb(dict(base_linear_speed=float('nan'), base_angular_speed=-1), 0)
        self.assertEqual((node.speed, node.turn), (1.0, 2.0))
        for _ in range(60):
            node.action(('speed', 0.9))
        self.assertEqual((node.speed, node.turn), (0.01, 0.01))

    def test_idle_is_silent_but_explicit_stop_still_takes_over(self):
        module = wiring.load_script('combined_keyboard')
        module.Twist = Mock
        node = module.CombinedKeyboard()
        wiring.grant_keyboard(node)
        node.publish_base()
        node.base_pub.publish.assert_not_called()
        node.action(('base_stop',))
        node.publish_base()
        node.base_pub.publish.assert_called_once()
        node.action(('move', 1, 0))
        node.publish_base()
        node.last_move = None
        node.publish_base()
        node.publish_base()
        self.assertEqual(node.base_pub.publish.call_count, 3)
        self.assertEqual(node.base_pub.publish.call_args.args[0].linear.x, 0)

    def test_standby_blocks_keyboard_motion_services_and_idle_zeros(self):
        module = wiring.load_script('combined_keyboard')
        module.Twist = Mock
        node = module.CombinedKeyboard()
        node.status_time = module.time.monotonic()
        for key in [('move',1,0), ('speed',1.1), 'enable','resume','confirm','up','stop']:
            node.action(key)
        node.publish_base()
        node.publish_lift()
        self.assertFalse(node.action('quit'))
        for service in (node.enable, node.confirm, node.reanchor, node.halt):
            service.assert_not_called()
        node.base_pub.publish.assert_not_called()
        node.lift_pub.publish.assert_not_called()
        self.assertEqual(node.speed, .15)

    def test_gamepad_takeover_clears_keyboard_and_blocks_auto_repeat(self):
        module = wiring.load_script('combined_keyboard')
        module.Twist = Mock
        node = module.CombinedKeyboard()
        with patch.object(module.time, 'monotonic', return_value=1.) as clock:
            wiring.grant_keyboard(node)
            node.status_cb(wiring.Message('{"enabled":true,"control_mode":3}'))
            node.action(('move',1,0))
            node.action('up')
            node.publish_base()
            node.publish_lift()
            self.assertEqual(node.lift_pub.publish.call_args.args[0].data, 1)
            self.assertGreater(node.control_speed, 0)
            wiring.grant_keyboard(node, 0)
            node.publish_base()
            node.publish_lift()
            self.assertEqual(node.base_pub.publish.call_args.args[0].linear.x, 0)
            self.assertEqual(node.lift_pub.publish.call_args.args[0].data, 0)
            self.assertIsNone(node.last_move)
            self.assertIsNone(node.last_arrow)
            node.base_pub.publish.reset_mock()
            node.lift_pub.publish.reset_mock()
            node.action(('move',1,0))
            for i in range(1, 10):
                clock.return_value += .1
                wiring.grant_keyboard(node, 1000000000 + i*100000000)
                node.action(('move',1,0))
                node.publish_base()
                node.publish_lift()
            node.base_pub.publish.assert_not_called()
            node.lift_pub.publish.assert_not_called()
            clock.return_value += .6
            wiring.grant_keyboard(node, 2500000000)
            node.publish_base()
            node.base_pub.publish.assert_not_called()
            node.action(('move',1,0))
            node.publish_base()
            self.assertGreater(node.control_speed, 0)

    def test_lease_loss_stale_replay_and_future_pulses_lock_keyboard(self):
        module = wiring.load_script('combined_keyboard')
        node = module.CombinedKeyboard()
        with patch.object(module.time, 'monotonic', return_value=1.) as clock:
            wiring.grant_keyboard(node)
            self.assertTrue(node.permit.allowed())
            clock.return_value += .16
            self.assertFalse(node.permit.allowed())
            for stamp, age in [(1000000000,0),(1200000000,180000000),(1400000000,-1)]:
                wiring.grant_keyboard(node, stamp, age)
                self.assertFalse(node.permit.allowed())

    def test_stop_immediately_clears_ramp_before_service(self):
        module = wiring.load_script('combined_keyboard')
        module.Twist = Mock
        node = module.CombinedKeyboard()
        wiring.grant_keyboard(node)
        node.action(('move', 1, 1))
        for _ in range(4):
            node.publish_base()
        node.base_pub.reset_mock()
        node.halt.side_effect = lambda: self.assertTrue(node.base_pub.publish.called)
        node.action('stop')
        node.publish_base()
        for call in node.base_pub.publish.call_args_list:
            twist = call.args[0]
            self.assertEqual((twist.linear.x, twist.angular.z), (0, 0))
