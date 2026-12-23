"""Offline admission tests. No ROS master, drivers or timers."""
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))


def scan(stamp, ranges=(1.0, 2., 3.)):
    return NS(header=NS(stamp=NS(to_sec=lambda: stamp), frame_id='laser'),
              range_min=0.1, range_max=15., ranges=ranges, angle_increment=0.01)


def lift_status(**changes):
    status = dict(session_id='session1', connected=True, feedback_valid=True,
                  error_status=0, error_status2=0, stop_latched=False,
                  can_reconnect_pending=False, home_active=False, recovering=False,
                  upper_escape_phase=None, stopping=False, drive_enabled=False, enabled=False)
    status.update(changes)
    return json.dumps(status)


def odometry(stamp):
    vec = NS(x=0., y=0., z=0.)
    return NS(header=NS(stamp=NS(to_sec=lambda: stamp), frame_id='odom_combined'),
              child_frame_id='base_footprint',
              pose=NS(pose=NS(position=vec, orientation=NS(x=0., y=0., z=0., w=1.))),
              twist=NS(twist=NS(linear=vec, angular=vec)))


class GuardTests(unittest.TestCase):
    def setUp(self):
        from outdoor_guard import Admission
        self.g = Admission()
        self.g.scan(scan(10), 10, 1)
        self.g.status([], 10, 10, 1)
        self.g.odometry(odometry(10), 10, 1)
        self.g.lift(lift_status(), 10, 1)

    def active(self):
        self.assertTrue(self.g.arm(10.01, 1.01))
        self.g.status([('new', 10.02)], 10.04, 10.04, 1.04)
        self.assertTrue(self.g.allow(10.05, 1.05))

    def test_no_implicit_control(self):
        self.assertFalse(self.g.allow(10, 1))
        self.assertTrue(self.g.arm(10.01, 1.01))
        self.assertFalse(self.g.allow(10.02, 1.02))
        self.g.status([('old', 9)], 10.03, 10.03, 1.03)
        self.assertFalse(self.g.allow(10.04, 1.04))

    def test_manual_does_not_resume(self):
        self.active()
        self.g.manual(1.08)
        self.assertFalse(self.g.allow(10.09, 1.09))
        self.assertFalse(self.g.arm(10.09, 1.09))
        self.g.scan(scan(11), 11, 2)
        self.g.odometry(odometry(11), 11, 2)
        self.g.lift(lift_status(), 11, 2)
        self.g.status([('new', 10.02)], 11, 11, 2)
        self.assertFalse(self.g.allow(11, 2))
        self.assertFalse(self.g.arm(11, 2))
        self.g.status([], 11.1, 11.1, 2.1)
        self.assertTrue(self.g.arm(11.11, 2.11))
        self.assertFalse(self.g.allow(11.12, 2.12))

    def test_scan_timeout_latches_even_after_recovery(self):
        self.active()
        self.g.status([('new', 10.02)], 10.25, 10.25, 1.25)
        self.assertFalse(self.g.allow(10.32, 1.32))
        self.g.scan(scan(10.33), 10.33, 1.33)
        self.assertFalse(self.g.allow(10.34, 1.34))

    def test_frozen_clock_does_not_extend_lease(self):
        self.active()
        self.assertFalse(self.g.allow(10.05, 1.31))

    def test_bad_scan(self):
        for value in [scan(10), scan(8), scan(11), scan(10.1, []),
                      scan(10.1, [float('nan')]), scan(10.1, [float('inf')])]:
            with self.subTest(value=value):
                self.setUp()
                self.active()
                self.g.scan(value, 10.1, 1.1)
                self.assertFalse(self.g.allow(10.11, 1.11))

    def test_remote_is_exclusive_and_loses_permission_on_gap(self):
        self.assertTrue(self.g.arm(10.01, 1.01, 'remote'))
        self.assertFalse(self.g.allow(10.02, 1.02))
        self.assertTrue(self.g.allow(10.02, 1.02, 'remote'))
        self.g.scan(scan(10.2), 10.2, 1.2)
        self.assertFalse(self.g.allow(10.4, 1.4, 'remote'))
        self.assertEqual(self.g.mode, 'manual')

    def test_changed_goal_requires_rearm(self):
        self.active()
        self.g.status([('different', 10.1)], 10.11, 10.11, 1.11)
        self.assertFalse(self.g.allow(10.12, 1.12))

    def test_command_gap_cannot_resume_motion(self):
        self.active()
        for t in [0.2, 0.4]:
            self.g.scan(scan(10+t), 10+t, 1+t)
            self.g.status([('new', 10.02)], 10+t, 10+t, 1+t)
        self.assertFalse(self.g.allow(10.41, 1.41))

    def test_recovery_before_watchdog_cannot_mask_gap(self):
        self.active()
        self.g.scan(scan(10.34), 10.34, 1.34)
        self.assertFalse(self.g.allow(10.34, 1.34))

    def test_missing_lift_or_odom_denies_arm(self):
        for attr in ('lift_at', 'odom_at'):
            self.setUp()
            setattr(self.g, attr, float('-inf'))
            self.assertFalse(self.g.arm(10.01, 1.01))

    def test_lift_fault_and_new_session_require_new_goal(self):
        for update in (dict(connected=False, feedback_valid=False),
                       dict(can_reconnect_pending=True), dict(session_id='new_session'),
                       dict(home_active=True), dict(drive_enabled=True)):
            with self.subTest(update=update):
                self.setUp()
                self.active()
                self.g.lift(lift_status(**update), 10.1, 1.1)
                self.assertEqual(self.g.mode, 'manual')
                self.g.lift(lift_status(), 10.2, 1.2)
                self.assertFalse(self.g.allow(10.2, 1.2))

    def test_odom_loss_invalidates_navigation_even_with_other_heartbeats(self):
        self.active()
        for t in (0.2, 0.4, 0.51):
            self.g.scan(scan(10+t), 10+t, 1+t)
            self.g.lift(lift_status(), 10+t, 1+t)
            self.g.status([('new', 10.02)], 10+t, 10+t, 1+t)
            allowed = self.g.allow(10+t, 1+t)
        self.assertFalse(allowed)
        self.assertEqual(self.g.reason, 'odometry missing/stale')


class Wiring(unittest.TestCase):
    def test_mux_only_accepts_guarded_nav(self):
        import yaml
        mux = yaml.safe_load((ROOT.parent/'wheeltec_joy_control/config/twist_mux.yaml').read_bytes())
        self.assertEqual({x['topic'] for x in mux['topics']}, {'cmd_vel_teleop','cmd_vel_nav_checked'})
        root = ET.parse(ROOT/'launch/include/base_serial.launch')
        self.assertIsNotNone(root.find('.//node[@type="outdoor_guard.py"]'))
        for planner in ['teb', 'dwa']:
            src = ET.parse(ROOT/f'launch/include/{planner}_local_planner.launch')
            self.assertIsNotNone(src.find('.//remap[@from="cmd_vel"][@to="cmd_vel_planned"]'))

    def test_overlay_does_not_restart_base(self):
        overlay = ROOT.parent/'all_control_command/launch/outdoor_overlay.launch'
        self.assertTrue(overlay.is_file())
        tree = ET.parse(overlay)
        for node in tree.iter('include'):
            self.assertFalse(node.get('file').endswith(('turn_on_wheeltec_robot.launch',
                                                       'base_serial.launch', 'lift.launch')))
        self.assertIsNone(tree.find("arg[@name='map_file']").get('default'))
        for package in ('all_control_command', 'turn_on_wheeltec_robot'):
            tree = ET.parse(ROOT.parent/package/'launch/navigation.launch')
            self.assertIsNone(tree.find("arg[@name='map_file']").get('default'))
            for node in tree.iter('include'):
                self.assertFalse(node.get('file').endswith(('turn_on_wheeltec_robot.launch', 'base_serial.launch', 'lift.launch')))
            self.assertIsNone(tree.find('.//node[@type="send_mark.py"]'))
