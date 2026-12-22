"""收回走真实控制器+内存CAN;不连接ROS或硬件."""
import pathlib
import sys
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src'))
from kinco_lift.canopen import SdoClient
from kinco_lift.controller import LiftConfig, LiftController, LiftError, LiftReject, HomeSupervisionStop
from kinco_lift.simulator import SimulatedCan
import test_ros_wiring as wiring


class HomeTests(unittest.TestCase):
    def setUp(self):
        self.cfg = LiftConfig(dict(
            motion_enabled=True, commissioning_confirmed=True, drive_limits_verified=True,
            keyboard_control_enabled=True, encoder_counts_per_rev=65536,
            mm_per_motor_rev=2.25, travel_mm=4190, max_motor_rpm=1000,
            max_speed_mm_s=37.5, acceleration_rps_s=100, keyboard_lower_position_counts=0,
            keyboard_upper_position_counts=122000000, keyboard_down_slow_counts=2900000,
            keyboard_up_slow_counts=119000000))
        self.bus = SimulatedCan(travel_mm=4190)
        self.bus.position = 50 * 65536 / 2.25
        self.parking = ''
        self.axis = LiftController(SdoClient(self.bus, timeout=0.02), self.cfg,
                                   lambda: '', recovery_interlock=lambda: self.parking)
        self.addCleanup(self.axis.close)
        self.axis.reference_from_frame()

    def start(self, **kwargs):
        self.assertTrue(callable(getattr(self.axis, 'home_to_lower_limit', None)),
                        'Full descent must be supervised by LiftController, not a second CAN master.')
        return self.axis.home_to_lower_limit(**kwargs)

    def speeds(self):
        return [int.from_bytes(data[4:8], 'little', signed=True)
                for can_id, data, remote in self.bus.sent
                if not remote and can_id == 0x601 and len(data) == 8
                and data[:4] == bytes([0x23, 0xFF, 0x60, 0])]

    def test_terminal_start_never_commands_cruise_pulse(self):
        self.start(cruise_rpm=1000, approach_rpm=100)
        self.assertLess(max(map(abs, self.speeds())), self.cfg.velocity_raw(101))
        self.assertTrue(self.axis.guard_active)

    def test_unowned_drive_enabled_blocks_home_and_false_disable_ack(self):
        self.bus.od[(0x6041, 0)][2] = 0x37
        with self.assertRaisesRegex(LiftReject, 'operation enabled'):
            self.start()
        self.assertTrue(self.axis.status()['drive_enabled'])
        with self.assertRaisesRegex(LiftReject, 'outside this session'):
            self.axis.disable()
        self.assertFalse(self.axis.took_control)
        self.assertEqual(self.speeds(), [])

    def test_default_is_100rpm_and_cancel_does_not_resume(self):
        self.start()
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], -self.cfg.velocity_raw(50))
        for rpm in (75, 100):
            self.axis.home_speed_step_at -= .11
            self.axis.poll()
            self.assertEqual(self.bus.od[(0x60FF, 0)][2], -self.cfg.velocity_raw(rpm))
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], -self.cfg.velocity_raw(100))
        self.axis.operator_halt()
        self.axis.poll()
        self.assertFalse(self.axis.recovering)
        self.assertFalse(self.bus.enabled)

    def test_home_runtime_policy_does_not_change_strict_entry(self):
        self.parking = 'Chassis not settled'
        self.axis.home_running_interlock = lambda: ''
        with self.assertRaisesRegex(LiftError, 'not settled'):
            self.start()
        self.parking = ''
        self.start()
        self.parking = 'dwell restarted'
        self.axis.poll()  # 运行时独立策略允许短尖峰，不重新要求入口静止等待。
        self.axis.home_running_interlock = lambda: 'Measured motion persists'
        with self.assertRaisesRegex(LiftError, 'persists'):
            self.axis.poll()

    def test_rb_interrupt_retains_frame_and_allows_manual_reenable(self):
        self.start()
        self.axis.interrupt_home()
        self.axis.interrupt_home()  # 允许停车后重试停稳确认，不恢复回位。
        self.assertFalse(self.axis.recovering)
        self.assertFalse(self.axis.home_active)
        self.assertFalse(self.axis.latched)
        self.assertTrue(self.axis.frame_confirmed)
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], 0)
        self.axis.poll()
        self.axis.disable()
        self.axis.confirm_keyboard_coordinates()
        self.axis.enable(keyboard=True)
        self.assertTrue(self.axis.armed)
        self.assertEqual(self.axis.control_mode, 3)
        self.assertEqual(self.axis.command_rpm, 0)

    def test_rb_interrupt_never_clears_fault_or_unknown_frame(self):
        self.start()
        self.axis.stop()
        with self.assertRaises(LiftReject):
            self.axis.interrupt_home()
        self.assertTrue(self.axis.latched)
        self.axis.latched = False
        self.axis.frame_confirmed = False
        with self.assertRaises(LiftReject):
            self.axis.interrupt_home()

    def test_explicit_cruise_is_reduced_before_entering_terminal_zone(self):
        self.bus.position = 150 * 65536 / 2.25
        self.axis.frame_confirmed = False
        self.axis.reference_from_frame()
        self.start(cruise_rpm=1000, approach_rpm=100)
        for _ in range(38):
            self.axis.home_speed_step_at -= .11
            self.axis._set_home_speed()
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], -self.cfg.velocity_raw(1000))
        self.bus.position = self.cfg.zones.down_switch + round(2 * 65536 / 2.25)
        self.axis.feedback_time = time.monotonic() - 1
        self.axis.poll()
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], -self.cfg.velocity_raw(100))

    def test_missing_frame_and_bad_speeds_never_enable(self):
        self.axis.frame_confirmed = False
        with self.assertRaises(LiftReject):
            self.start()
        self.assertFalse(self.bus.enabled)

        self.axis.frame_confirmed = True
        for args in (dict(cruise_rpm=float('nan')), dict(cruise_rpm=1001),
                     dict(approach_rpm=101), dict(approach_rpm=0)):
            with self.subTest(args=args), self.assertRaises(LiftReject):
                self.start(**args)
        self.assertFalse(self.bus.enabled)

    def test_home_respects_configured_linear_speed_cap(self):
        self.cfg.max_speed = 10
        self.cfg.zones.fast = 200
        with self.assertRaises(LiftReject):
            self.start(cruise_rpm=1000)
        self.assertFalse(self.bus.enabled)

    def test_dual_limits_are_not_success_and_never_enable(self):
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          3 if index == 0x60FD else original(index, *a, **kw)):
            with self.assertRaises(LiftError):
                self.start()
        self.assertFalse(self.bus.enabled)
        self.assertFalse(any(self.speeds()))

    def test_chassis_motion_blocks_and_interrupts_descent(self):
        self.parking = 'Chassis has not remained stationary long enough.'
        with self.assertRaisesRegex(LiftError, 'Chassis'):
            self.start()
        self.assertFalse(self.bus.enabled)
        self.parking = ''
        self.start()
        self.parking = 'Chassis velocity command is nonzero.'
        with self.assertRaisesRegex(LiftError, 'Chassis'):
            self.axis.poll()

    def test_lost_lower_switch_stops_at_bounded_raw_floor(self):
        self.start()
        self.bus.position = 0
        self.axis.feedback_time = time.monotonic() - 1
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          (0 if index == 0x60FD else -60000 if index == 0x6063 else original(index, *a, **kw))):
            with self.assertRaisesRegex(LiftError, 'lower|Lower|frame'):
                self.axis.poll()

    def test_lower_limit_completion_confirms_stop_before_disable(self):
        self.start()
        self.bus.position = 0
        self.axis.feedback_time = time.monotonic() - 1
        self.axis.poll()
        self.assertTrue(self.axis.recovering and self.axis.home_active)
        self.assertFalse(self.bus.enabled)
        self.axis.poll()
        self.axis.home_stable_since -= .21
        self.axis.poll()
        self.axis.poll()
        self.assertFalse(self.axis.recovering)
        self.assertFalse(self.bus.enabled)
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], 0)

    def test_final_verification_waits_for_stable_feedback_without_reenabling(self):
        self.start()
        self.bus.position = 0
        self.axis.feedback_time -= 1
        self.axis.poll()
        original = self.axis.sdo.read
        # 失能后的速度/开关瞬态，即12-22终检故障的候选输入。
        for index_to_change, value in ((0x606C, self.cfg.velocity_raw(85)), (0x60FD, 0)):
            with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                              value if index == index_to_change else original(index, *a, **kw)):
                self.axis.poll()
                self.assertTrue(self.axis.home_active)
                self.assertIsNone(self.axis.home_stable_since)
                self.assertFalse(self.bus.enabled)
        self.axis.poll()
        self.axis.home_stable_since -= .21
        self.axis.poll()
        self.axis.poll()
        self.assertFalse(self.axis.recovering or self.axis.latched or self.bus.enabled)
        self.assertEqual(self.axis.reference, 0)
        self.assertEqual(self.speeds()[-1], 0)

    def test_final_verification_timeout_latches_and_never_descends_again(self):
        self.start()
        self.bus.position = 0
        self.axis.feedback_time -= 1
        self.axis.poll()
        self.axis.home_finish_deadline -= 3
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          0 if index == 0x60FD else original(index, *a, **kw)):
            with self.assertRaises(HomeSupervisionStop) as exc:
                self.axis.poll()
        self.axis.fail(exc.exception)
        self.assertTrue(self.axis.latched and self.axis.home_retryable and self.axis.frame_confirmed)
        self.assertFalse(self.bus.enabled)
        self.axis.acknowledge_home_stop()
        self.assertFalse(self.axis.latched or self.bus.enabled)

    def test_overspeed_recoverable_stop_requires_fresh_healthy_reference(self):
        self.start()
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          -self.cfg.velocity_raw(131.4068) if index == 0x606C else original(index, *a, **kw)):
            with self.assertRaisesRegex(HomeSupervisionStop, '131.41rpm.*126.00rpm') as exc:
                self.axis.poll()
        self.axis.fail(exc.exception)
        self.assertTrue(self.axis.latched and self.axis.home_retryable)
        self.assertTrue(self.axis.frame_confirmed)
        self.assertFalse(self.bus.enabled)
        self.axis.acknowledge_home_stop()
        self.assertFalse(self.axis.latched or self.bus.enabled)
        self.axis.enable(keyboard=True)
        self.assertTrue(self.bus.enabled)
        self.assertEqual(self.axis.command_rpm, 0)

    def test_overspeed_then_precision_fault_revokes_recovery(self):
        self.start()
        self.axis.fail(HomeSupervisionStop('Overspeed'))
        self.bus.od[(0x6410, 3)][2] = 32768
        with self.assertRaises(LiftError) as exc:
            self.axis.acknowledge_home_stop()
        self.axis.fail(exc.exception)
        self.assertFalse(self.axis.home_retryable or self.axis.frame_confirmed)
        self.assertTrue(self.axis.latched)

    def test_severe_or_reverse_overspeed_is_not_retryable(self):
        for rpm in (-200, 131.4):
            with self.subTest(rpm=rpm):
                if not self.axis.frame_confirmed:
                    self.axis.reset()
                    self.axis.reference_from_frame()
                self.start()
                original = self.axis.sdo.read
                with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                                  round(self.cfg.velocity_raw(abs(rpm)) * (1 if rpm > 0 else -1))
                                  if index == 0x606C else original(index, *a, **kw)):
                    with self.assertRaisesRegex(LiftError, 'Severe/reversed') as exc:
                        self.axis.poll()
                self.axis.fail(exc.exception)
                self.assertFalse(self.axis.home_retryable or self.axis.frame_confirmed or self.bus.enabled)

    def test_lower_stop_timeout_is_two_seconds_from_trigger(self):
        self.start()
        self.bus.position = 0
        self.axis.feedback_time = time.monotonic() - 1
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          self.cfg.velocity_raw(2) if index == 0x606C else original(index, *a, **kw)):
            self.axis.poll()
            self.axis.recover_halt_started = time.monotonic() - 3
            with self.assertRaisesRegex(LiftError, 'standstill'):
                self.axis.poll()

    def test_lower_release_during_stopping_never_resumes_descent(self):
        self.start()
        self.bus.position = 0
        self.axis.feedback_time = time.monotonic() - 1
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          self.cfg.velocity_raw(2) if index == 0x606C else original(index, *a, **kw)):
            self.axis.poll()
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          0 if index == 0x60FD else original(index, *a, **kw)):
            with self.assertRaisesRegex(LiftError, 'released'):
                self.axis.poll()
        self.assertEqual(self.bus.od[(0x60FF, 0)][2], 0)

    def test_reversal_is_rejected(self):
        self.start()
        self.bus.position += 2 * 65536 / 2.25
        self.axis.feedback_time = time.monotonic() - 0.3
        with self.assertRaisesRegex(LiftError, 'away|direction|reversed'):
            self.axis.poll()

    def test_lower_signal_far_from_origin_is_not_success(self):
        self.start()
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          1 if index == 0x60FD else original(index, *a, **kw)):
            with self.assertRaisesRegex(LiftError, 'Lower|lower'):
                self.axis.poll()

    def test_home_stall_and_overspeed_are_faults(self):
        self.start()
        original = self.axis.sdo.read
        with patch.object(self.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          self.cfg.velocity_raw(200) if index == 0x606C else original(index, *a, **kw)):
            with self.assertRaisesRegex(LiftError, 'speed'):
                self.axis.poll()
        self.axis.home_progress_time = time.monotonic() - 6
        self.axis.home_progress_position = self.axis.position - 10000
        with self.assertRaisesRegex(LiftError, 'progress|stall'):
            self.axis.poll()

    def test_install_registers_both_keyboard_and_home_client(self):
        cmake = (pathlib.Path(__file__).resolve().parents[1] / 'CMakeLists.txt').read_text(encoding='utf-8')
        self.assertIn('scripts/combined_keyboard.py', cmake)
        self.assertIn('scripts/quick_home.py', cmake)


class HomeNodeTests(unittest.TestCase):
    def setUp(self):
        params = dict(simulate=True, require_base_feedback=False, motion_enabled=True,
                      commissioning_confirmed=True, drive_limits_verified=True,
                      keyboard_control_enabled=True, encoder_counts_per_rev=65536,
                      mm_per_motor_rev=2.25, travel_mm=4190, max_motor_rpm=1000,
                      max_speed_mm_s=37.5, acceleration_rps_s=100)
        modules, self.ros, _ = wiring.ros_stubs(params)
        self.modules = patch.dict(sys.modules, modules)
        self.modules.start()
        self.node = wiring.load_script('lift_node').LiftNode()
        self.bus = self.node.axis.sdo.transport
        self.bus.position = self.node.cfg.zones.lower + 50 * 65536 / 2.25
        self.assertTrue(self.node.reference_from_frame(None).success)

    def tearDown(self):
        self.node.shutdown()
        self.modules.stop()

    def test_service_starts_supervised_home_and_denies_base_permit(self):
        self.assertIn('~home_to_lower_limit', [c.args[0] for c in self.ros.Service.call_args_list])
        self.assertTrue(self.node.home_to_lower_limit(None).success)
        self.node.base_motion_requested = True
        self.assertFalse(self.node.base_permission(self.node.axis.status()))
        self.assertTrue(self.node.axis.recovering)
        self.assertTrue(self.node.axis.guard_active)

    def test_rb_lb_lb_interrupt_reenable_and_full_home(self):
        n = self.node
        self.assertTrue(n.prepare_manual(None).success)
        for interrupt in (True, False):
            self.assertTrue(n.keyboard_stop(None).success)
            self.assertTrue(n.enable_keyboard(wiring.Message(False)).success)
            self.assertTrue(n.confirm_keyboard(None).success)
            self.assertTrue(n.home_to_lower_limit(None).success)
            n.publish()
            self.assertIn(' home ', n.manual_pub.publish.call_args.args[0].data)
            self.assertFalse(n.prepare_manual(None).success)
            if interrupt:
                self.assertTrue(n.interrupt_home(None).success)
                self.assertEqual(n.home_id, n.interrupted_home_id)
                self.assertTrue(n.prepare_manual(None).success)
                self.assertTrue(self.bus.enabled)
                self.assertEqual(n.axis.command_rpm, 0)
            else:
                self.assertNotEqual(n.home_id, n.interrupted_home_id)
                self.bus.lower_counts += 100
                self.bus.position = self.bus.lower_counts
                n.axis.feedback_time -= 1
                n.axis.poll()
                self.assertFalse(self.bus.enabled)
                self.assertTrue(n.axis.home_active)
                n.axis.poll()
                n.axis.home_stable_since -= .21
                n.axis.poll()
                n.axis.poll()
                self.assertEqual(n.axis.reference, self.bus.lower_counts)
                self.assertEqual(n.axis.status()['position_mm'], 0)

    def test_rb_service_stops_home_disables_then_allows_enable(self):
        self.assertTrue(self.node.home_to_lower_limit(None).success)
        response = self.node.interrupt_home(None)
        self.assertTrue(response.success, response.message)
        self.assertFalse(self.node.axis.armed)
        self.assertFalse(self.node.axis.recovering)
        self.assertFalse(self.node.axis.latched)
        self.assertTrue(self.node.confirm_keyboard(None).success)
        self.assertTrue(self.node.enable_keyboard(wiring.Message(True)).success)

    def test_rb_interrupt_retry_after_standstill_timeout(self):
        self.assertTrue(self.node.home_to_lower_limit(None).success)
        original = self.node.axis.poll
        def still_decelerating():
            original()
            self.node.axis.busy = True
        with patch.object(self.node.axis, 'poll', side_effect=still_decelerating):
            self.assertFalse(self.node.interrupt_home(None).success)
        self.assertFalse(self.node.axis.recovering)
        self.assertFalse(self.node.axis.latched)
        self.assertTrue(self.node.interrupt_home(None).success)
        self.assertFalse(self.node.axis.armed)

    def test_wrong_lower_signal_stops_and_latches_through_ros_boundary(self):
        self.assertTrue(self.node.home_to_lower_limit(None).success)
        original = self.node.axis.sdo.read
        with patch.object(self.node.axis.sdo, 'read', side_effect=lambda index, *a, **kw:
                          1 if index == 0x60FD else original(index, *a, **kw)):
            self.assertFalse(self.node._run(self.node.axis.poll)[0])
        self.assertTrue(self.node.axis.latched)
        self.assertFalse(self.bus.enabled)

    def test_joy_home_requires_live_lease_and_expires_in_real_node(self):
        n = self.node
        self.assertFalse(n.home_to_lower_limit(None, from_joy=True).success)
        n.joy_lease_at = time.monotonic()
        self.assertTrue(n.home_to_lower_limit(None, from_joy=True).success)
        n.joy_lease_at -= .6
        self.assertFalse(n._run(n.axis.poll)[0])
        self.assertTrue(n.axis.latched)
        self.assertFalse(n.axis.home_retryable or self.bus.enabled)

    def test_explicit_rb_recovers_overspeed_but_not_real_fault(self):
        n = self.node
        self.assertTrue(n.home_to_lower_limit(None).success)
        n.axis.fail(HomeSupervisionStop('Overspeed'))
        self.assertTrue(n.prepare_manual(None).success)
        self.assertTrue(self.bus.enabled)
        self.assertFalse(n.axis.latched)
        n.axis.fail(LiftError('Drive fault'))
        self.assertFalse(n.prepare_manual(None).success)
        self.assertFalse(self.bus.enabled)

    def test_lb_settling_feedback_is_distinct_from_other_task(self):
        n = self.node
        n.axis.poll()
        n.axis.velocity = n.cfg.velocity_raw(155)
        n.publish()
        self.assertIn(' settling ', n.manual_pub.publish.call_args.args[0].data)
        n.axis.velocity = 0
        n.publish()
        self.assertIn(' idle ', n.manual_pub.publish.call_args.args[0].data)
