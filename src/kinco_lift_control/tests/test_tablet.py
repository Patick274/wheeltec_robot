import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from kinco_lift.tablet_maps import Overlay, Snapshot, map_path
from kinco_lift.tablet_session import Session


class LeaseTests(unittest.TestCase):
    def setUp(self):
        clock = patch('kinco_lift.tablet_session.time.monotonic', return_value=12.)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.permit = Mock()
        self.permit.snapshot.return_value = (1, '')
        self.s = Session(Mock(), Mock(), self.permit)
        self.s.accept('claim', dict(epoch=self.s.epoch, at=12.))
        self.data = dict(lease=self.s.lease, seq=1, at=12., op='one')
        self.s.begin(dict(op='one', kind='navigation'))

    def test_interrupted_permit_does_not_auto_resume(self):
        self.permit.snapshot.return_value = (2, '')
        self.s.check()
        self.s.halt.assert_called_once()
        self.assertIsNone(self.s.lease)
        with self.assertRaises(ValueError):
            self.s.accept('beat', self.data)

    def test_exclusive_and_stale(self):
        with self.assertRaises(ValueError):
            self.s.accept('claim', dict(epoch=self.s.epoch, at=12.))
        with self.assertRaises(ValueError):
            self.s.accept('beat', dict(self.data, at=10.))
        self.s.pulse.assert_not_called()

    def test_release_overtaken_by_idle_heartbeat_still_stops(self):
        self.s.accept('beat', dict(self.data, seq=3, op=''))
        self.s.accept('stop', dict(self.data, seq=2))
        self.s.halt.assert_called_once()
        self.assertIsNone(self.s.active)

    def test_stopped_motion_never_resumes(self):
        self.s.accept('beat', self.data)
        self.s.accept('stop', dict(self.data, seq=3))
        with self.assertRaises(ValueError):
            self.s.accept('drive', dict(self.data, seq=2))
        self.s.accept('beat', dict(self.data, seq=4))
        self.s.pulse.assert_called_once()
        self.s.halt.assert_called_once()

    def test_wrong_operation_cannot_extend_deadline(self):
        self.clock.return_value += .25
        self.s.accept('beat', dict(self.data, op='wrong'))
        self.clock.return_value += .06
        self.s.check()
        self.assertIsNone(self.s.lease)
        self.s.halt.assert_called_once()

    def test_manual_takeover_requires_new_claim(self):
        self.s.manual()
        with self.assertRaises(ValueError):
            self.s.accept('beat', self.data)
        self.s.halt.assert_called_once()


class GridTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.grid = Snapshot(NS(header=NS(frame_id='map'), data=(0, 100, -1, 0),
            info=NS(width=2, height=2, resolution=.5, origin=NS(
                position=NS(x=3, y=-1), orientation=NS(x=0, y=0, z=math.sqrt(.5), w=math.sqrt(.5))))))

    def test_save_orientation_no_overwrite(self):
        self.grid.save(self.root, '实验场')
        path = map_path(self.root, '实验场')
        self.assertEqual(json.loads(path.read_text())['image'], 'map.pgm')
        with Image.open(path.with_suffix('.pgm')) as image:
            self.assertEqual(image.tobytes(), bytes([205, 254, 254, 0]))
        self.assertTrue(self.grid.render().startswith(b'\x89PNG'))
        with self.assertRaises(ValueError):
            self.grid.save(self.root, '实验场')
        with self.assertRaises(ValueError):
            map_path(self.root, '../map')

    def test_rotated_origin_and_unknown_or_occupied(self):
        data = dict(revision=self.grid.meta['revision'], x=2.75, y=-.75, yaw=0)
        self.grid.validate_pose(data)
        for change in [dict(x=2.25), dict(y=-.25), dict(x=7), dict(revision='old'), dict(yaw=math.nan)]:
            with self.assertRaises(ValueError):
                self.grid.validate_pose(dict(data, **change))

    def test_external_launch_not_replaced_and_save_failure_keeps_map(self):
        launch = Overlay(self.root, lambda: ['/map'])
        with self.assertRaises(ValueError):
            launch.start('mapping')
        launch.proc, launch.mode, launch.snapshot = Mock(), 'mapping', self.grid
        launch.proc.poll.return_value = None
        with self.assertRaises(ValueError):
            launch.execute('finish', dict(name='..'))
        self.assertEqual(launch.mode, 'mapping')
        launch.proc.wait.assert_not_called()

    def test_external_map_archive_does_not_stop_nodes(self):
        launch = Overlay(self.root, lambda: ['/map'])
        launch.snapshot = self.grid
        with patch.object(launch, 'stop') as stop:
            launch.execute('archive', dict(name='外部地图'))
            stop.assert_not_called()
        self.assertEqual(launch.maps(), ['外部地图'])

    def test_launch_allowlist(self):
        launch = Overlay(self.root, lambda: [])
        with patch('subprocess.Popen') as popen:
            with self.assertRaises(ValueError):
                launch.start('shell')
            launch.start('mapping')
            popen.assert_called_once_with(['roslaunch', 'all_control_command', 'outdoor_overlay.launch',
                                           'mode:=mapping'], start_new_session=True)


class ConsoleTests(unittest.TestCase):
    def setUp(self):
        from test_ros_wiring import ros_stubs, load_script, Message
        modules, self.ros, proxies = ros_stubs({})
        modules['rospkg'] = Mock()
        modules['kinco_lift.tablet_view'] = Mock()
        with patch.dict(sys.modules, modules):
            self.web = load_script('web_param_server')
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        with patch.dict(sys.modules, modules), patch.object(self.web.threading, 'Thread'):
            self.app = self.web.Console(Path(tmp.name))
        self.app.tuner.status_cb(Message(json.dumps(dict(session_id='can1', home_interlock='',
                                                        connected=True, feedback_valid=True))))
        self.app.tuner.params = dict(base_linear=.09, base_angular=.2)
        self.app.scene.guard = 'manual / startup'
        self.permit = self.app.session.permit
        self.permit.ros.Time = Mock()
        self.grant(123456789)
        self.lease = self.app.operate('claim', dict(epoch=self.app.session.epoch, at=self.web.time.monotonic()))['lease']
        self.data = dict(lease=self.lease, seq=1, at=self.web.time.monotonic(), session='can1')

    def grant(self, stamp):
        self.permit.ros.Time.now.return_value.to_nsec.return_value = stamp
        self.permit.receive(NS(data=NS(to_nsec=lambda: stamp)))

    def test_online_gamepad_blocks_even_neutral_and_revokes_navigation(self):
        self.app.operate('goal', self.data)
        self.grant(0)
        self.app.session.check()
        self.app.arm['navigation'].assert_called_with(False)
        self.assertIsNone(self.app.session.lease)
        with self.assertRaisesRegex(ValueError, '手柄'):
            self.app.operate('claim', dict(self.data, epoch=self.app.session.epoch))
        self.grant(223456789)
        with self.assertRaises(ValueError):
            self.app.operate('drive', dict(self.data, forward=1, turn=0))

    def test_missing_arbiter_denies_new_and_current_drives(self):
        self.app.operate('drive', dict(self.data, forward=1, turn=0))
        self.permit.deadline -= 1
        self.app.session.check()
        self.app.arm['tablet'].assert_called_with(False)
        with self.assertRaisesRegex(ValueError, '手柄'):
            self.app.operate('claim', dict(self.data, epoch=self.app.session.epoch))

    def test_proportional_axes_and_malformed_heartbeat(self):
        self.app.tuner.params.update(base_linear=1, base_angular=2)
        r = self.app.operate('drive', dict(self.data, forward=.5, turn=-.25))
        cmd = json.loads(self.app.pub.publish.call_args.args[0].data)
        self.assertEqual((cmd['x'],cmd['w']), (.075,-.0625))
        data = dict(self.data, op=r['op'], seq=2, forward=-.7, turn=.4)
        self.app.operate('beat', data)
        cmd = json.loads(self.app.pub.publish.call_args.args[0].data)
        self.assertAlmostEqual(cmd['x'], -.105)
        self.assertEqual(cmd['w'], .1)
        self.app.operate('beat', dict(data, seq=3, forward=0, turn=0))
        cmd = json.loads(self.app.pub.publish.call_args.args[0].data)
        self.assertEqual((cmd['x'],cmd['w']), (0, 0))
        with self.assertRaises(ValueError):
            self.app.operate('beat', dict(data, seq=4, turn=math.nan))
        self.app.arm['tablet'].assert_called_with(False)
        self.assertIsNone(self.app.session.active)

    def test_out_of_range_axes_rejected_without_arming(self):
        for i, val in enumerate((2, True, None, -2, math.inf, '1', 0)):
            with self.assertRaises(ValueError):
                self.app.operate('drive', dict(self.data, seq=i+1, forward=val, turn=0))
        self.app.arm['tablet'].assert_not_called()

    def test_tablet_left_turn_and_stop(self):
        reply = self.app.operate('drive', dict(self.data, forward=0, turn=1))
        cmd = json.loads(self.app.pub.publish.call_args.args[0].data)
        self.assertEqual((cmd['kind'], cmd['x'], cmd['w']), ('tablet', 0, .2))
        self.assertEqual(cmd['op'], reply['op'])
        self.app.operate('stop', dict(self.data, seq=2))
        self.app.arm['tablet'].assert_called_with(False)
        self.app.arm['navigation'].assert_not_called()

    def test_failed_goal_validation_disarms_guard(self):
        self.app.scene.pose.side_effect = ValueError('occupied')
        with self.assertRaises(ValueError):
            self.app.operate('goal', self.data)
        self.app.arm['navigation'].assert_called_with(False)
        self.assertIsNone(self.app.session.active)

    def test_denies_foreign_lease_and_changed_can_session(self):
        for changes in [dict(lease='bogus'), dict(session='old')]:
            with self.assertRaises(ValueError):
                self.app.operate('up', dict(self.data, **changes))
        self.app.lift.assert_not_called()

    def test_auth_before_api_access(self):
        handler = self.web.Handler.__new__(self.web.Handler)
        handler.server = NS(key=b'Bearer secret', app=self.app)
        handler.headers = {}
        handler.send = Mock()
        handler.do_POST()
        self.assertEqual(handler.send.call_args.kwargs['status'], 401)
        handler.headers = dict(Authorization='Bearer secret')
        self.assertTrue(handler.auth())

    def test_stale_status_locks_tuning(self):
        self.app.tuner.status_time -= 10
        self.assertTrue(self.app.tuner.lock_reason())
        with self.assertRaises(ValueError):
            self.app.operate('drive', dict(self.data, forward=1, turn=0))
        self.app.pub.publish.assert_not_called()
