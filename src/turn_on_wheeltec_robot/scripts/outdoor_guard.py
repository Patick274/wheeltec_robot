#!/usr/bin/env python3
"""ROS1 navigation / remote admission. Only forwards new commands, never replays."""
import json
import math
import threading
import time


class Admission:
    def __init__(self):
        self.scan_at = self.status_at = self.manual_at = self.cmd_at = -math.inf
        self.scan_stamp = self.status_stamp = 0
        self.odom_at = self.lift_at = -math.inf
        self.odom_stamp = 0
        self.lift_session = None
        self.lift_reason = 'no lift feedback'
        self.running = []
        self.mode = 'manual'
        self.reason = 'startup'
        self.goal = None

    def stop(self, reason):
        self.mode, self.reason, self.goal = 'manual', reason, None
        self.cmd_at = -math.inf

    def scan(self, msg, ros, now):
        self.check(ros, now)
        stamp = msg.header.stamp.to_sec()
        if (not msg.header.frame_id or not 0 < stamp <= ros or stamp <= self.scan_stamp
                or ros - stamp > 0.30 or not math.isfinite(msg.angle_increment)
                or msg.angle_increment == 0 or not math.isfinite(msg.range_max)
                or not 0 <= msg.range_min < msg.range_max
                or not any(math.isfinite(x) and msg.range_min <= x <= msg.range_max
                           for x in msg.ranges)):
            self.scan_at = -math.inf
            self.stop('invalid scan')
            return
        self.scan_stamp, self.scan_at = stamp, now

    def status(self, running, stamp, ros, now):
        self.check(ros, now)
        if not 0 < stamp <= ros or stamp <= self.status_stamp or ros - stamp > 0.6:
            self.status_at = -math.inf
            if self.mode == 'navigation':
                self.stop('stale goal status')
            return
        self.status_at, self.status_stamp, self.running = now, stamp, running
        if self.mode != 'navigation':
            return
        if not running and self.goal is None:
            return
        if len(running) != 1:
            self.stop('goal ended or ambiguous')
            return
        key, created = running[0]
        if not key or not self.armed_stamp < created <= stamp or self.goal not in (None, key):
            self.stop('old or replaced goal')
            return
        self.goal = key

    def manual(self, now, reason='manual takeover'):
        self.manual_at = now
        self.stop(reason)

    def odometry(self, msg, ros, now):
        self.check(ros, now)
        stamp = msg.header.stamp.to_sec()
        pose, vel = msg.pose.pose, msg.twist.twist
        values = (pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
                  vel.linear.x, vel.linear.y, vel.angular.z)
        if (not msg.header.frame_id or not msg.child_frame_id
                or not self.odom_stamp < stamp <= ros or ros-stamp > 0.5
                or not all(math.isfinite(v) for v in values)):
            self.odom_at = -math.inf
            if self.mode != 'manual':
                self.stop('invalid odometry')
            return
        self.odom_at, self.odom_stamp = now, stamp

    def lift(self, raw, ros, now):
        self.check(ros, now)
        try:
            status = json.loads(raw)
            session = status['session_id']
            if not isinstance(session, str) or not session:
                raise ValueError('missing session')
            healthy = (status['connected'] is True and status['feedback_valid'] is True
                       and status['error_status'] == status['error_status2'] == 0
                       and status['stop_latched'] is False and not status['can_reconnect_pending']
                       and not status['home_active'] and not status['recovering']
                       and not status['upper_escape_phase'] and not status['stopping']
                       and (status['drive_enabled'] is False or
                            (status['drive_enabled'] is True and status['enabled'] is True)))
        except (ValueError, KeyError, TypeError):
            self.lift_at = -math.inf
            self.lift_reason = 'invalid lift feedback'
            if self.mode != 'manual':
                self.stop(self.lift_reason)
            return
        changed = self.lift_session is not None and session != self.lift_session
        self.lift_session = session
        self.lift_at = now if healthy else -math.inf
        self.lift_reason = '' if healthy else 'lift unavailable: ' + str(status.get('message') or 'fault, recovery or home in progress')
        if self.mode != 'manual' and (changed or not healthy):
            self.stop('lift session changed' if changed else self.lift_reason)

    def scan_ok(self, ros, now):
        return 0 <= now-self.scan_at <= 0.30 and 0 <= ros-self.scan_stamp <= 0.30

    def status_ok(self, ros, now):
        return 0 <= now-self.status_at <= 0.6 and 0 <= ros-self.status_stamp <= 0.6

    def health_reason(self, ros, now):
        if not self.scan_ok(ros, now):
            return 'scan timeout'
        if not (0 <= now-self.odom_at <= 0.5 and 0 <= ros-self.odom_stamp <= 0.5):
            return 'odometry missing/stale'
        if not 0 <= now-self.lift_at <= 0.5:
            return self.lift_reason or 'lift feedback timeout'
        return ''

    def arm(self, ros, now, mode='navigation'):
        if mode not in ('navigation', 'remote') or self.mode != 'manual':
            return False
        self.reason = self.health_reason(ros, now)
        if now-self.manual_at <= 0.5:
            self.reason = 'manual input recently active'
        elif self.running:
            self.reason = 'previous goal still active'
        elif mode == 'navigation' and not self.status_ok(ros, now):
            self.reason = 'goal status missing/stale'
        if self.reason:
            return False
        self.mode, self.armed_stamp, self.armed_at = mode, ros, now
        self.reason = 'waiting for new goal' if mode == 'navigation' else 'waiting for remote command'
        return True

    def check(self, ros, now):
        if self.mode == 'manual':
            return
        reason = self.health_reason(ros, now)
        if reason:
            self.stop(reason)
        elif self.mode == 'navigation' and not self.status_ok(ros, now):
            self.stop('status timeout')
        elif self.cmd_at != -math.inf and now-self.cmd_at > 0.3:
            self.stop('command timeout')
        elif self.cmd_at == -math.inf and now-self.armed_at > 10:
            self.stop('authorization expired')

    def allow(self, ros, now, source='navigation'):
        self.check(ros, now)
        if self.mode != source or source not in ('navigation', 'remote'):
            return False
        if source == 'navigation' and self.goal is None:
            return False
        self.cmd_at, self.reason = now, 'active'
        return True


def run():
    import rospy
    from actionlib_msgs.msg import GoalID, GoalStatus, GoalStatusArray
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Int8, String, Time
    from std_srvs.srv import SetBool, SetBoolResponse

    rospy.init_node('outdoor_guard')
    lock = threading.RLock()
    state = Admission()
    out = rospy.Publisher('/cmd_vel_nav_checked', Twist, queue_size=1)
    cancel = rospy.Publisher('/move_base/cancel', GoalID, queue_size=1)
    report = rospy.Publisher('~state', String, queue_size=1, latch=True)
    last_report = None

    def update(fn, *args):
        nonlocal last_report
        with lock:
            old = state.mode
            result = fn(*args, rospy.Time.now().to_sec(), time.monotonic())
            if old != 'manual' and state.mode == 'manual':
                out.publish(Twist())
                if old == 'navigation':
                    cancel.publish(GoalID())
            label = state.mode + ' / ' + state.reason
            if label != last_report:
                report.publish(String(data=label))
                last_report = label
            return result

    def takeover(*_):
        update(lambda ros, now: state.manual(now))

    def service(req, mode):
        if not req.data:
            takeover()
            return SetBoolResponse(True, 'disarmed')
        with lock:
            ok = update(lambda ros, now: state.arm(ros, now, mode))
            return SetBoolResponse(ok, 'armed: '+mode if ok else state.mode+' / '+state.reason)

    def status(msg):
        active = [(s.goal_id.id, s.goal_id.stamp.to_sec()) for s in msg.status_list
                  if s.status in (GoalStatus.ACTIVE, GoalStatus.PREEMPTING, GoalStatus.RECALLING)]
        # A sole pending goal may be transitioning to ACTIVE. Never inherit a queued second goal.
        pending = sum(s.status == GoalStatus.PENDING for s in msg.status_list)
        with lock:
            if (pending and (active or pending > 1 or state.mode != 'navigation' or state.goal)) or any(
                    s.status in (GoalStatus.PREEMPTING, GoalStatus.RECALLING) for s in msg.status_list):
                active.append(('', 0))
            update(state.status, active, msg.header.stamp.to_sec())

    def command(msg, source):
        with lock:
            if source != state.mode:
                return
            x, y, w = msg.linear.x, msg.linear.y, msg.angular.z
            if (not all(math.isfinite(v) for v in (x,y,w)) or y != 0 or msg.linear.z
                    or msg.angular.x or msg.angular.y):
                update(lambda ros, now: state.stop('invalid command'))
                return
            if not update(lambda ros, now: state.allow(ros, now, source)):
                return
            # First outdoor trial: preserve curvature at the keyboard starting speeds.
            scale = max(1.0, math.hypot(x,y)/0.15, abs(w)/0.25)
            cmd = Twist()
            cmd.linear.x, cmd.linear.y, cmd.angular.z = x/scale, y/scale, w/scale
            out.publish(cmd)

    rospy.Subscriber('/scan', LaserScan, lambda m: update(state.scan, m), queue_size=1)
    rospy.Subscriber('/odom', Odometry, lambda m: update(state.odometry, m), queue_size=1)
    rospy.Subscriber('/lift/status', String, lambda m: update(state.lift, m.data), queue_size=1)
    rospy.Subscriber('/move_base/status', GoalStatusArray, status, queue_size=1)
    rospy.Subscriber('/cmd_vel_teleop', Twist, takeover, queue_size=1)
    rospy.Subscriber('/manual/joy_intent', Time, takeover, queue_size=1)
    rospy.Subscriber('/initialpose', PoseWithCovarianceStamped,
                     lambda _: update(lambda ros, now: state.manual(now, 'initial pose changed')), queue_size=1)
    rospy.Subscriber('/lift/keyboard_command', Int8, lambda m: takeover() if m.data else None, queue_size=1)
    rospy.Subscriber('/cmd_vel_planned', Twist, command, callback_args='navigation', queue_size=1)
    rospy.Subscriber('/cmd_vel_nav', Twist, command, callback_args='remote', queue_size=1)
    rospy.Service('~arm_navigation', SetBool, lambda req: service(req, 'navigation'))
    rospy.Service('~arm_remote', SetBool, lambda req: service(req, 'remote'))
    rospy.on_shutdown(takeover)
    while not rospy.is_shutdown():
        update(state.check)
        time.sleep(0.02)


if __name__ == '__main__':
    run()
