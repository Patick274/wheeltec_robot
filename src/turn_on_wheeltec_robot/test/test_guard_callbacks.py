"""Test the real guard subscriptions and cancel/zero outputs with in-memory ROS."""
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'kinco_lift_control/src'))
import outdoor_guard
from test_outdoor_guard import lift_status, odometry


def twist(x=0.):
    return NS(linear=NS(x=x,y=0.,z=0.), angular=NS(x=0.,y=0.,z=0.))


def stamp(t):
    return NS(to_sec=lambda: t, to_nsec=lambda: round(t*1e9))


class CallbackTests(unittest.TestCase):
    def setUp(self):
        self.t = 10.
        self.sub, self.srv, self.pub = {}, {}, {}
        ros = Mock()
        ros.Time.now.side_effect = lambda: stamp(self.t)
        ros.is_shutdown.return_value = True
        ros.Service.side_effect = lambda key, typ, fn: self.srv.update({key:fn})
        ros.Publisher.side_effect = lambda key, *a, **kw: self.pub.setdefault(key, Mock())
        def subscribe(key, typ, fn, queue_size, callback_args=None):
            self.sub[key] = fn if callback_args is None else lambda m: fn(m, callback_args)
        ros.Subscriber.side_effect = subscribe
        modules = {'rospy':ros, 'sensor_msgs.msg':Mock(), 'std_msgs.msg':Mock(), 'nav_msgs.msg':Mock(),
                   'geometry_msgs.msg':NS(Twist=twist,PoseWithCovarianceStamped=object), 'actionlib_msgs.msg':Mock(),
                   'std_srvs.srv':NS(SetBool=object,SetBoolResponse=lambda ok, reason:ok)}
        modules['actionlib_msgs.msg'].GoalStatus = NS(ACTIVE=1,PREEMPTING=6,RECALLING=7,PENDING=0)
        permit_clock = patch('kinco_lift.keyboard_permit.time', NS(monotonic=lambda:self.t))
        permit_clock.start()
        self.addCleanup(permit_clock.stop)
        clock = patch.object(outdoor_guard, 'time', NS(monotonic=lambda:self.t))
        clock.start()
        self.addCleanup(clock.stop)
        with patch.dict(sys.modules, modules):
            outdoor_guard.run()
        self.out = self.pub['/cmd_vel_nav_checked'].publish
        self.cancel = self.pub['/move_base/cancel'].publish
        self.scan()
        self.status([])
        self.sub['/odom'](odometry(self.t))
        self.sub['/lift/status'](NS(data=lift_status()))
        self.t += .02
        self.assertTrue(self.srv['~arm_navigation'](NS(data=True)))
        self.t += .02
        self.status([NS(status=1,goal_id=NS(id='g1',stamp=stamp(self.t)))])
        self.sub['/cmd_vel_planned'](twist(.6))
        self.assertAlmostEqual(self.out.call_args.args[0].linear.x, .15)

    def scan(self):
        self.sub['/scan'](NS(header=NS(stamp=stamp(self.t),frame_id='laser'),angle_increment=.1,
                            ranges=[1.],range_min=.1,range_max=10.))

    def status(self, goals):
        self.sub['/move_base/status'](NS(header=NS(stamp=stamp(self.t)),status_list=goals))

    def verify_stop(self):
        self.cancel.assert_called_once()
        self.assertEqual(self.out.call_args.args[0].linear.x,0.)
        self.t += .01
        self.scan()
        self.sub['/cmd_vel_planned'](twist(.1))
        self.sub['/cmd_vel_nav'](twist(.2))
        self.assertEqual(self.out.call_count,2)

    def switch_to_tablet(self, mode):
        self.srv['~arm_navigation'](NS(data=False))
        self.t += .55
        self.sub['/odom'](odometry(self.t))
        self.sub['/lift/status'](NS(data=lift_status()))
        self.scan()
        self.status([])
        self.t += .01
        self.assertFalse(self.srv[mode](NS(data=True)))
        self.sub['/manual/keyboard_permit'](NS(data=stamp(self.t)))
        self.assertTrue(self.srv[mode](NS(data=True)))
        self.t += .01
        self.cancel.reset_mock()
        self.out.reset_mock()

    def pulse(self, kind, op='abc', age=0):
        import json
        self.sub['/tablet/pulse'](NS(data=json.dumps(
            dict(kind=kind, op=op, at=self.t-age, x=0, w=-1))))

    def test_neutral_gamepad_revokes_tablet_with_no_joy_intent(self):
        self.switch_to_tablet('~arm_tablet')
        self.pulse('tablet')
        self.sub['/manual/keyboard_permit'](NS(data=stamp(0)))
        self.t += .01
        self.scan()
        self.assertEqual(self.out.call_args.args[0].angular.z, 0.)
        self.assertFalse(self.srv['~arm_tablet'](NS(data=True)))

    def test_tablet_does_not_inherit_hx_or_stale_and_cannot_resume(self):
        self.switch_to_tablet('~arm_tablet')
        self.sub['/cmd_vel_nav'](twist(.1))
        self.pulse('tablet', age=.4)
        self.out.assert_not_called()
        self.pulse('tablet')
        self.assertEqual(self.out.call_args.args[0].angular.z, -.25)
        self.t += .02
        self.pulse('tablet', 'other')
        self.assertEqual(self.out.call_count, 1)
        self.sub['/manual/joy_intent'](NS())
        self.assertEqual(self.out.call_args.args[0].angular.z, 0)
        self.pulse('tablet')
        self.assertEqual(self.out.call_count, 2)

    def test_tablet_navigation_requires_fresh_heartbeat_even_with_planner(self):
        self.switch_to_tablet('~arm_tablet_navigation')
        self.pulse('navigation')
        goal = NS(status=1, goal_id=NS(id='tablet-abc', stamp=stamp(self.t)))
        self.t += .1
        self.scan()
        self.status([goal])
        self.sub['/cmd_vel_planned'](twist(.1))
        self.assertEqual(self.out.call_args.args[0].linear.x, .1)
        self.sub['/manual/keyboard_permit'](NS(data=stamp(self.t)))
        self.t += .10
        self.sub['/manual/keyboard_permit'](NS(data=stamp(self.t)))
        self.t += .11
        self.sub['/cmd_vel_planned'](twist(.1))
        self.cancel.assert_called_once()
        self.assertEqual(self.out.call_args.args[0].linear.x, 0.)

    def test_takeover_emits_zero_cancel_and_blocks_both(self):
        self.sub['/cmd_vel_teleop'](twist())
        self.verify_stop()

    def test_stale_scan_blocks_before_next_timer(self):
        self.t += .28
        self.sub['/cmd_vel_planned'](twist(.1))
        self.verify_stop()

    def test_pending_goal_cannot_replace_active_goal(self):
        self.t += .02
        self.status([NS(status=1,goal_id=NS(id='g1',stamp=stamp(10.04))),
                     NS(status=0,goal_id=NS(id='g2',stamp=stamp(self.t)))])
        self.verify_stop()

    def test_joy_button_intent_emits_zero_and_cancel(self):
        self.sub['/manual/joy_intent'](NS(data=stamp(self.t)))
        self.verify_stop()

    def test_can_loss_emits_zero_and_cancel(self):
        self.sub['/lift/status'](NS(data=lift_status(connected=False, feedback_valid=False)))
        self.verify_stop()

    def test_initial_pose_change_cancels_active_goal(self):
        self.sub['/initialpose'](NS())
        self.verify_stop()

    def test_differential_drive_rejects_lateral_command(self):
        msg = twist(.1)
        msg.linear.y = .01
        self.sub['/cmd_vel_planned'](msg)
        self.verify_stop()
