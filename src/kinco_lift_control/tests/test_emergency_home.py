"""Direct recovery script, fake transport only. Never opens a physical interface."""
import sys
import unittest
from unittest.mock import Mock, patch

import test_ros_wiring as wiring
from test_configuration import flat_config
from kinco_lift import canopen


class EmergencyTests(unittest.TestCase):
    def setUp(self):
        self.cfg = flat_config(wiring.ROOT / 'config/lift.yaml')
        self.lower = self.cfg['keyboard_lower_position_counts']
        modules, self.ros, _ = wiring.ros_stubs(self.cfg)
        self.ros.init_node = Mock()
        self.ros.is_shutdown = Mock(return_value=False)
        modules['rosnode'] = Mock()
        modules['rosnode'].get_node_names.return_value = []
        with patch.dict(sys.modules, modules):
            self.home = wiring.load_script('emergency_home')
        self.home.SocketCan = Mock()
        self.home.time = Mock(monotonic=Mock(return_value=1))
        self.home.SdoClient = Mock()
        self.bus = self.home.SdoClient.return_value
        self.bus.read.side_effect = self.read
        self.state = iter([0x21, 0x23, 0x27, 0x23, 0x21])
        self.frames = [(self.lower + 10000, 0), (self.lower, 1), (self.lower, 1)]
        self.frame = -1

    def read(self, index, **kwargs):
        if index == 0x6041:
            return next(self.state)
        if index == 0x6063:
            self.frame = min(self.frame + 1, len(self.frames) - 1)
            return self.frames[self.frame][0]
        if index == 0x60FD:
            return self.frames[self.frame][1]
        if index == 0x6061:
            return 3
        if index == 0x606C:
            return 0
        raise AssertionError(hex(index))

    def targets(self):
        return [c.args[1] for c in self.bus.write.call_args_list if c.args[0] == 0x60FF and c.args[1]]

    def test_start_near_lower_never_cruises(self):
        self.frames.insert(1, (self.lower + 9000, 0))
        self.assertEqual(self.home.main(), 0)
        self.assertEqual(self.targets(), [-1789570])

    def test_both_limits_reject_before_control(self):
        self.frames = [(self.lower, 3)]
        self.assertNotEqual(self.home.main(), 0)
        self.bus.write.assert_not_called()

    def test_released_switch_is_not_success(self):
        self.frames[-1] = (self.lower, 0)
        self.assertNotEqual(self.home.main(), 0)

    def test_shutdown_before_first_command(self):
        self.ros.is_shutdown.return_value = True
        self.assertNotEqual(self.home.main(), 0)
        self.bus.write.assert_not_called()

    def test_shutdown_while_moving(self):
        self.frames.insert(1, (self.lower + 9000, 0))
        self.ros.is_shutdown.side_effect = lambda: bool(self.targets())
        self.assertNotEqual(self.home.main(), 0)
        self.assertTrue(self.targets())
        self.assertEqual(self.bus.write.call_args_list[-1].args[:2], (0x6040, 6))

    def test_limit_lost_after_disable_is_not_success(self):
        self.frames.append((self.lower, 0))
        self.assertNotEqual(self.home.main(), 0)

    def test_reverse_aborts_before_another_target(self):
        self.frames.insert(1, (self.lower + 20000, 0))
        self.assertNotEqual(self.home.main(), 0)
        self.assertFalse(self.targets())

    def test_lost_session_uses_unconfirmed_stop(self):
        self.frames.insert(1, (self.lower + 9000, 0))
        def fail(index, value, **kw):
            if index == 0x60FF and value:
                self.bus.write.side_effect = OSError('session invalid')
                raise OSError('lost CAN')
        self.bus.write.side_effect = fail
        with self.assertRaises(OSError):
            self.home.main()
        self.bus.halt_unconfirmed.assert_called_once()
        self.home.SocketCan.return_value.close.assert_called_once()

    def test_missing_authorization(self):
        self.cfg['motion_enabled'] = False
        self.assertNotEqual(self.home.main(), 0)
        self.home.SocketCan.assert_not_called()

    def test_huge_downward_jump_cannot_confirm_lower(self):
        self.frames[0] = (self.lower + 20000000, 0)
        self.assertNotEqual(self.home.main(), 0)
        self.assertFalse(self.targets())

    def test_claim_requested_for_direct_access(self):
        self.home.main()
        self.home.SocketCan.assert_called_once_with('can0', exclusive_node=1)

    def test_busy_axis_prevents_second_can_open(self):
        with patch.object(canopen, 'socket') as sockets:
            lock = sockets.socket.return_value
            lock.bind.side_effect = OSError('already bound')
            with self.assertRaises(canopen.CanError):
                canopen.SocketCan('can0', exclusive_node=1)
            sockets.socket.assert_called_once_with(sockets.AF_UNIX, sockets.SOCK_DGRAM)
            lock.close.assert_called_once()
