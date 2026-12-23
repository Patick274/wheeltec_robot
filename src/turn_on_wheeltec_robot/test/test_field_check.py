import json
import sys
import unittest
import tempfile
from unittest.mock import Mock, patch
from pathlib import Path
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


class StopReport(unittest.TestCase):
    def test_can_recovery_trace_retains_original_usb_error(self):
        from field_check import merge_evidence
        report = dict(start_unix_s=1., end_unix_s=3., timeline=[])
        with tempfile.TemporaryDirectory() as folder:
            trace = Path(folder)/'exit.jsonl'
            trace.write_text(json.dumps(dict(event='can_lost', unix_s=2., session_id='old',
                                             error='Tx URB aborted (-32)', recovery_state='waiting')))
            merge_evidence(report, None, trace)
        self.assertEqual(report['timeline'][0][2]['error'], 'Tx URB aborted (-32)')
        self.assertEqual(report['timeline'][0][2]['recovery_state'], 'waiting')

    def test_align_lb_usb_loss_can_and_exit_without_inferring_cause(self):
        from field_check import summarize, merge_evidence
        def joy(t, lb):
            return NS(header=NS(stamp=NS(to_sec=lambda: t)), buttons=[0]*4+[lb, 0])
        report = summarize([('/joy', joy(10, 0), 10.),
                            ('/joy', joy(10.1, 1), 10.1),
                            ('/manual/joy_result', NS(data='service_begin keyboard_stop'), 10.12),
                            ('/joy', joy(0, 0), 10.3),
                            ('/lift/status', NS(data='{"connected":false,"message":"CAN invalid"}'), 10.4),
                            ('/joy', joy(11, 0), 11.)], None)
        with tempfile.TemporaryDirectory() as folder:
            kernel, trace = Path(folder)/'kernel.jsonl', Path(folder)/'exit.jsonl'
            kernel.write_text('bad\n' + '\n'.join(json.dumps(dict(__REALTIME_TIMESTAMP=t, MESSAGE=m))
                              for t, m in [(10150000, 'usb disconnect'), (10350000, 'Tx URB aborted'),
                                           (30000000, 'xpad'), (10170000, 'other')]))
            trace.write_text('{"event":"waitpid","unix_s":10.6,"code":1}')
            merge_evidence(report, kernel, trace)
        self.assertEqual([row[1] for row in report['timeline']],
                         ['LB', 'joy_result', 'kernel', 'joy_invalid_or_lost', 'kernel',
                          'lift', 'lift_exit', '/joy_gap_s'])
        self.assertEqual(report['evidence']['kernel'], dict(matched=2, invalid=1))
        self.assertFalse(report['timeline'][5][2]['connected'])

    def test_kernel_collection_closes_on_record_failure(self):
        from field_check import kernel_record
        proc = Mock()
        with tempfile.TemporaryDirectory() as folder, patch('field_check.subprocess.Popen', return_value=proc) as popen:
            with self.assertRaisesRegex(RuntimeError, 'bag failed'):
                with kernel_record(Path(folder), True):
                    raise RuntimeError('bag failed')
        proc.terminate.assert_called_once()
        proc.wait.assert_called_once_with(timeout=2)
        self.assertIn('_TRANSPORT=kernel', popen.call_args.args[0])
        self.assertNotIn('--kernel', popen.call_args.args[0])

    def test_kernel_logger_absence_does_not_prevent_bag_recording(self):
        from field_check import kernel_record
        with tempfile.TemporaryDirectory() as folder, patch('field_check.subprocess.Popen', side_effect=OSError('missing')):
            with kernel_record(Path(folder), True):
                recorded = True
            self.assertTrue(recorded)
            self.assertIn('missing', (Path(folder)/'kernel.stderr').read_text(encoding='utf8'))
    def test_lift_restart_and_lb_diagnostics(self):
        from field_check import summarize
        def status(session, counts):
            return NS(data=json.dumps(dict(connected=True, session_id=session, position_counts=counts)))
        report = summarize([('/lift/status', status('a', 196523), 1.),
                            ('/lift/status', status('a', 196524), 1.1),
                            ('/manual/joy_result', NS(data='lift_disable accepted'), 1.5),
                            ('/lift/status', NS(data='invalid'), 2.),
                            ('/lift/status', status('b', 1467307), 3.)], None)
        self.assertEqual(report['joy_results'], [(.5, 'lift_disable accepted')])
        self.assertEqual(len(report['lift_sessions']), 2)
        self.assertEqual(report['lift_sessions'][1]['delta_counts'], 1270783)

    def test_tail_loss_and_commands_after_zero(self):
        from field_check import summarize
        def command(x):
            return NS(linear=NS(x=x, y=0), angular=NS(z=0))
        report = summarize([('/scan', NS(), 10.), ('/cmd_vel', command(0), 10.25),
                            ('/cmd_vel', command(.1), 11.)], .125)
        self.assertEqual(report['topics']['/scan']['end_gap_s'], 1.)
        self.assertEqual(report['first_zero_delay_s'], .125)
        self.assertEqual(report['nonzero_after_zero_delay_s'], .875)
        self.assertIsNone(report['stop'])

    def test_stale_or_future_odom_is_inconclusive(self):
        from field_check import summarize
        def sequence(offset):
            for i in range(10):
                t = 100 + i / 10
                v = NS(linear=NS(x=.1 if not i else 0, y=0), angular=NS(z=0))
                yield '/odom', NS(header=NS(stamp=NS(to_sec=lambda: t+offset)),
                                  pose=NS(pose=NS(position=NS(x=0, y=0))),
                                  twist=NS(twist=v)), t
        self.assertIsNotNone(summarize(sequence(0), .02)['stop'])
        for offset in (-1., .5):
            self.assertIsNone(summarize(sequence(offset), .02)['stop'])

    def test_motion_to_dwell(self):
        from field_check import stop_window
        result = stop_window([(0,0.,.2),(.1,.02,.2),(.2,.03,0),(.3,.03,0),(.4,.03,0),(.5,.03,0),
                              (.6,.03,0),(.7,.03,0),(.8,.03,0)], 0)
        self.assertAlmostEqual(result['delay_s'], .2)
        self.assertAlmostEqual(result['travel_m'], .03)

    def test_missing_or_restarted_feedback(self):
        from field_check import stop_window
        for seq in [[], [(0,0,.3)], [(0,0,.3),(.1,.02,0),(.9,.02,0)],
                    [(0,0,0),(.1,0,0)], [(0,0,.3),(.1,.01,0),(.2,.03,.3)]]:
            self.assertIsNone(stop_window(seq, 0))

    def test_scan_arrival_and_stamp_are_separate(self):
        from field_check import summarize
        s = NS(header=NS(stamp=NS(to_sec=lambda: 9.95)))
        report = summarize([('/scan',s,10.),('/scan',s,10.1),('/scan',s,10.5)], None)
        self.assertEqual(report['topics']['/scan']['nonadvancing_stamp'], 2)
        self.assertAlmostEqual(report['topics']['/scan']['max_gap_s'],.4)
        self.assertIsNone(report['stop'])
