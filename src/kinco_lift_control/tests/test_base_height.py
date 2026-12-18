"""底盘运动限速,顶端米制高度及在线定位降速;全部使用内存传输."""
import pathlib
import sys
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'src'))
from kinco_lift.canopen import SdoClient
from kinco_lift.controller import LiftConfig, LiftController, LiftError
from kinco_lift.interlock import ParkingInterlock
from kinco_lift.simulator import SimulatedCan


class HomeSpikeTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        clock = patch('kinco_lift.interlock.time.monotonic', side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.p = ParkingInterlock()
        self.p.odometry(0, 0, 0)
        for _ in range(21):
            self.now += .05
            self.p.odometry(0, 0, 0)
        self.assertEqual(self.p.reason(), '')

    def sample(self, dt, vx=0, wz=0):
        self.now += dt
        self.p.odometry(vx, 0, wz)

    def test_one_spike_requires_no_new_dwell_but_entry_stays_strict(self):
        self.sample(.05, .047)
        self.assertTrue(self.p.reason())
        self.assertEqual(self.p.home_running_reason(.1), '')
        self.sample(.05)
        self.assertEqual(self.p.home_running_reason(.1), '')
        self.assertTrue(self.p.reason())

    def test_sustained_motion_stops(self):
        self.sample(.01, .006)
        self.sample(.11, .006)
        self.assertTrue(self.p.home_running_reason(.1))

    def test_repeated_spikes_exhaust_budget(self):
        for _ in range(3):
            self.sample(.05, .047)
            self.sample(.05)
        self.assertTrue(self.p.home_running_reason(.1))

    def test_command_and_stale_and_nan_stop_without_grace(self):
        self.p.command(.01, 0, 0)
        self.assertTrue(self.p.home_running_reason(.1))
        self.p.command(0, 0, 0)
        self.sample(.01, float('nan'))
        self.assertTrue(self.p.home_running_reason(.1))
        self.sample(.01)
        self.now += .51
        self.assertTrue(self.p.home_running_reason(.1))

    def test_default_remains_strict(self):
        self.sample(.01, .006)
        self.assertEqual(self.p.home_running_reason(), self.p.reason())


class MovingChassisTests(unittest.TestCase):
    def setUp(self):
        self.p = ParkingInterlock(stationary_s=0.001)
        self.p.odometry(0, 0, 0)
        self.p.stationary_since -= 1

    def test_command_active_follows_command_presence_only(self):
        self.assertFalse(self.p.command_active())
        self.p.command(0.2, 0, 0)
        self.assertTrue(self.p.command_active())
        self.assertEqual(self.p.health_reason(), '')
        self.assertTrue(self.p.reason())  # 严格停车确认仍按旧语义.
        self.p.command(0, 0, 0)
        self.assertFalse(self.p.command_active())

    def test_measured_motion_never_counts_as_command(self):
        # 柱子晃动/底盘滚动只影响互锁与许可握手,不能冒充命令压速度帽.
        for vx, vy, wz in ((0.1, 0, 0), (0, 0.1, 0), (0, 0, 0.1)):
            self.p.odometry(vx, vy, wz)
            self.assertFalse(self.p.command_active())
            self.assertEqual(self.p.health_reason(), '')
            self.assertTrue(self.p.reason())

    def test_command_stream_loss_expires_active(self):
        self.p.command(0.2, 0, 0)
        self.p.command_time -= 1
        self.assertFalse(self.p.command_active())

    def test_stale_or_invalid_is_not_merely_slow(self):
        self.p.odom_time -= 10
        self.assertIn('stale', self.p.health_reason())
        self.p.odometry(float('nan'), 0, 0)
        self.assertIn('invalid', self.p.health_reason())
        self.p.odometry(0, 0, 0)
        self.p.command(0, float('inf'), 0)
        self.assertIn('invalid', self.p.health_reason())

    def test_dwell_after_motion_still_blocks_parking_reason(self):
        self.p.command(0.1, 0, 0)
        self.p.command(0, 0, 0)
        self.p.odometry(0, 0, 0)
        self.p.dwell = 1
        self.assertTrue(self.p.reason())
        self.p.stationary_since -= 2
        self.assertEqual(self.p.reason(), '')


class HeightAndSpeedTests(unittest.TestCase):
    def setUp(self):
        self.params = dict(motion_enabled=True, commissioning_confirmed=True,
                           drive_limits_verified=True, keyboard_control_enabled=True,
                           speed_zones_enabled=True, encoder_counts_per_rev=65536,
                           mm_per_motor_rev=2.25, travel_mm=4190, max_motor_rpm=1000,
                           max_speed_mm_s=37.5, initial_top_height_m=0.8,
                           motion_timeout_s=110)
        self.cfg = LiftConfig(self.params)
        self.bus = SimulatedCan(travel_mm=(122303105 - 147599) * 2.25 / 65536,
                                lower_counts=147599)
        self.cap, self.reason = 1000, ''
        self.axis = LiftController(SdoClient(self.bus, timeout=0.02), self.cfg,
                                   lambda: self.reason, lambda: self.cap)

    def tearDown(self):
        self.axis.close()

    def start_position(self):
        self.axis.enable()
        self.axis.reference_here()

    def test_absolute_top_height_is_initial_plus_extension_not_increment(self):
        self.start_position()
        self.axis.move_top_height(1.1)
        self.assertEqual(self.bus.target, 147599 + round(300 * 65536 / 2.25))
        self.assertAlmostEqual(self.axis.target_mm, 300, places=4)
        self.assertAlmostEqual(self.axis.status()['target_top_height_m'], 1.1)
        self.assertAlmostEqual(self.axis.status()['top_height_m'], 0.8, places=2)

    def test_unmeasured_initial_height_disables_only_top_height_service(self):
        self.axis.cfg.initial_top_height = None
        self.start_position()
        with self.assertRaisesRegex(LiftError, 'initial_top_height_m'):
            self.axis.move_top_height(1.1)
        self.axis.move(10, 1)
        self.assertTrue(self.axis.busy)
        self.assertIsNone(self.axis.status()['top_height_m'])

    def test_height_requires_reference_and_rejects_below_base_nan_or_overtravel(self):
        self.axis.enable()
        with self.assertRaisesRegex(LiftError, 'reference'):
            self.axis.move_top_height(1.1)
        self.axis.reference_here()
        for value in (0.7, float('nan'), float('inf'), 100, 0.8):
            with self.subTest(value=value), self.assertRaises(LiftError):
                self.axis.move_top_height(value)
        self.assertFalse(self.bus.moving)

    def test_moving_base_caps_height_move_before_trigger(self):
        self.cap = 100
        self.start_position()
        self.axis.move_top_height(1.1)
        self.assertEqual(self.axis.position_rpm, 100)
        self.assertEqual(self.bus.od[(0x6081, 0)][2], self.cfg.velocity_raw(100))

    def test_base_starts_during_move_and_stop_does_not_restore_fast_speed(self):
        self.start_position()
        self.axis.move_top_height(1.1)
        self.assertEqual(self.axis.position_rpm, 1000)
        target = self.bus.target
        self.cap = 100
        self.axis.apply_speed_limits()
        self.assertEqual(self.axis.position_rpm, 100)
        self.assertEqual(self.bus.target, target)
        self.cap = 1000
        self.axis.poll()
        self.assertEqual(self.axis.position_rpm, 100)

    def test_legacy_jog_and_move_also_obey_chassis_cap(self):
        self.cap = 100
        self.start_position()
        self.axis.move(0.5, 37.5, jog=True)
        self.assertEqual(self.axis.position_rpm, 100)

    def test_keyboard_cap_dip_recovers_without_repress(self):
        # 速度帽抖动(如短暂底盘命令)只临时降速;帽恢复后自动回巡航,无需松键重按.
        # 2026-12-02根因:旧实现把帽后rpm喂给慢速锁存,一次100帽抖即永久慢速.
        self.axis.confirm_keyboard_coordinates()
        self.axis.enable(keyboard=True)
        self.axis.keyboard_command(0)
        self.axis.keyboard_command(1)
        self.assertEqual(self.axis.command_rpm, 1000)
        self.cap = 100
        self.axis.apply_speed_limits()
        self.assertEqual(self.axis.command_rpm, 100)
        self.cap = 1000
        self.axis.poll()
        self.assertEqual(self.axis.command_rpm, 1000)

    def teleport(self, counts):
        # 注入位置并同步跳变检测基准,只用于跨巡航区长距离位移.
        self.bus.position = counts
        self.bus.od[(0x6063, 0)][2] = counts
        self.axis.feedback_position = counts

    def test_approach_zone_still_latches_slow_until_release(self):
        # 位置分区慢速锁存保留:进接近区后位置抖动不回快速,松键重按(已停稳)才解除.
        self.axis.confirm_keyboard_coordinates()
        self.axis.enable(keyboard=True)
        self.axis.keyboard_command(0)
        self.axis.keyboard_command(1)
        self.assertEqual(self.axis.command_rpm, 1000)
        self.teleport(119390000)  # up_switch边界, 分区给慢速
        self.axis.poll()
        self.assertEqual(self.axis.command_rpm, 100)
        self.teleport(119390000 - 100000)  # 抖回巡航区(留出100rpm爬行余量), 锁存不放行
        self.axis.poll()
        self.assertEqual(self.axis.command_rpm, 100)
        self.axis.keyboard_command(0)
        self.axis.poll()  # 仿真器落实零速
        self.axis.keyboard_command(0)  # 静止确认, 解除中立要求
        self.axis.keyboard_command(1)  # 重按: 锁存已清且仍在巡航区
        self.assertEqual(self.axis.command_rpm, 1000)

    def test_feedback_loss_still_stops_not_permission_to_move_slowly(self):
        self.start_position()
        self.axis.move_top_height(1.1)
        self.reason = 'Chassis odometry missing/stale'
        with self.assertRaisesRegex(LiftError, 'stale'):
            self.axis.apply_speed_limits()

    def test_position_mode_also_slows_at_upper_zone(self):
        # 扩大人工仿真预算只用于策略单测,不是实机工作制设置.
        self.axis.cfg.timeout = 300
        self.axis.budget.limit = 300
        self.start_position()
        self.axis.move_top_height(0.8 + 4.15)
        self.bus.position = 119400000
        self.axis.feedback_time = None  # 人工放置,分区测试;坐标跳变另有专门用例.
        self.axis.poll()
        self.assertEqual(self.axis.position_rpm, 100)

    def test_position_mode_also_slows_at_lower_zone_when_descending(self):
        """下行越过3060000减速开关同样降到100rpm;与上行119390000对称."""
        self.start_position()
        self.bus.position = 10000000
        self.axis.feedback_time = None  # 人工放置,分区测试;坐标跳变另有专门用例.
        self.axis.poll()
        self.axis.move(10, 37.5)
        self.assertEqual(self.axis.position_rpm, 1000)
        self.bus.position = 3000000
        self.axis.feedback_time = None
        self.axis.poll()
        self.assertEqual(self.axis.position_rpm, 100)
        self.assertEqual(self.bus.od[(0x6081, 0)][2], self.cfg.velocity_raw(100))

    def test_profile_speed_clears_after_arrival_for_base_permission(self):
        self.start_position()
        self.axis.move_top_height(1.1)
        self.bus.position = self.bus.target
        self.axis.feedback_time = None  # 人工模拟到位,不代表真实运动跳变可放行.
        self.bus.moving = False
        self.bus.od[(0x6041, 0)][2] |= 0x400
        self.axis.poll()
        self.assertFalse(self.axis.busy)
        self.assertEqual(self.axis.position_rpm, 0)

    def test_configuration_rejects_bad_initial_height_or_cap(self):
        for key, value in (('initial_top_height_m', 0), ('initial_top_height_m', -1),
                           ('initial_top_height_m', float('nan')), ('base_moving_max_rpm', 101)):
            with self.subTest(key=key, value=value), self.assertRaises(LiftError):
                LiftConfig(dict(self.params, **{key: value}))


if __name__ == '__main__':
    unittest.main()
