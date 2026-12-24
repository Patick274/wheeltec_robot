"""ROS1 map and marker adapter. All tablet poses use metres in the map frame."""
import math
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseActionGoal
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .tablet_maps import Snapshot, yaw


class Scene:
    def __init__(self, overlay):
        self.overlay = overlay
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf)
        self.scan = self.path = self.odom = None
        self.guard = ''
        self.last_grid = -math.inf
        self.previous = None
        self.initial = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
        self.goal = rospy.Publisher('/move_base/goal', MoveBaseActionGoal, queue_size=1)
        self.subs = [
            rospy.Subscriber('/map', OccupancyGrid, self.grid, queue_size=1, buff_size=2**24),
            rospy.Subscriber('/scan', LaserScan, lambda m: setattr(self, 'scan', m), queue_size=1),
            rospy.Subscriber('/odom', Odometry, lambda m: setattr(self, 'odom', m), queue_size=1),
            rospy.Subscriber('/move_base/GlobalPlanner/plan', Path,
                             lambda m: setattr(self, 'path', m), queue_size=1),
            rospy.Subscriber('/outdoor_guard/state', String,
                             lambda m: setattr(self, 'guard', m.data), queue_size=1)]

    def grid(self, msg):
        generation = self.overlay.generation
        try:
            snap = Snapshot(msg)
            if generation == self.overlay.generation:
                self.previous = self.overlay.snapshot
                self.overlay.snapshot, self.last_grid = snap, time.monotonic()
        except (ValueError, OverflowError, TypeError) as exc:
            rospy.logwarn_throttle(5, 'Map rejected: %s', exc)

    def expire_external(self):
        if (self.overlay.mode == 'idle' and self.overlay.snapshot
                and time.monotonic()-self.last_grid > .75 and not self.subs[0].get_num_connections()):
            self.overlay.reset()
            self.previous = None

    def transform(self, frame, stamp=None):
        try:
            t = self.tf.lookup_transform('map', frame.strip('/'), stamp or rospy.Time(0))
            if not -1.1 <= (rospy.Time.now()-t.header.stamp).to_sec() <= .75:
                return None
            tr = t.transform
            p = [tr.translation.x, tr.translation.y, yaw(tr.rotation)]
            return p if all(map(math.isfinite, p)) else None
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None

    @staticmethod
    def fresh(msg, limit):
        return msg is not None and 0 <= (rospy.Time.now()-msg.header.stamp).to_sec() <= limit

    def view(self):
        scan, plan, odom = self.scan, self.path, self.odom
        laser, path, speed = [], [], None
        snap = self.overlay.snapshot
        robot = self.transform('base_footprint') if snap else None
        live = self.fresh(scan, .30)
        if live and snap:
            pose = self.transform(scan.header.frame_id, scan.header.stamp) or self.transform(scan.header.frame_id)
            if pose:
                x, y, a = pose
                for i in range(0, len(scan.ranges), max(1, len(scan.ranges)//400)):
                    r = scan.ranges[i]
                    if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                        angle = a+scan.angle_min+i*scan.angle_increment
                        laser.append([round(x+r*math.cos(angle), 3), round(y+r*math.sin(angle), 3)])
        if self.fresh(plan, 3) and plan.header.frame_id.strip('/') == 'map':
            path = [[p.pose.position.x, p.pose.position.y] for p in plan.poses[::max(1, len(plan.poses)//500)]]
        if self.fresh(odom, .5):
            speed = [odom.twist.twist.linear.x, odom.twist.twist.angular.z]
        return dict(map=snap.meta if snap else None, robot=robot, scan=live, laser=laser, path=path,
                    speed=speed, guard=self.guard, mode=self.overlay.mode, name=self.overlay.name,
                    note=self.overlay.note, maps=self.overlay.maps())

    def pose(self, data, op=None):
        snap = self.overlay.snapshot
        if self.overlay.mode != 'navigation' or not snap:
            raise ValueError('请先加载导航地图')
        x, y, angle = snap.validate_pose(data)
        if op:
            if not self.goal.get_num_connections() or not self.transform('base_footprint'):
                raise ValueError('等待 move_base 与 map → base_footprint 定位反馈')
            msg = MoveBaseActionGoal()
            msg.goal_id.id = 'tablet-'+op
            msg.header.stamp = msg.goal_id.stamp = rospy.Time.now()
            target, pub = msg.goal.target_pose, self.goal
            pose = target.pose
        else:
            if not self.initial.get_num_connections():
                raise ValueError('等待 AMCL 订阅初始位姿')
            msg = target = PoseWithCovarianceStamped()
            pose, pub = msg.pose.pose, self.initial
            msg.pose.covariance[0] = msg.pose.covariance[7] = .25
            msg.pose.covariance[35] = (math.pi/12)**2
        target.header.frame_id, target.header.stamp = 'map', rospy.Time.now()
        pose.position.x, pose.position.y = x, y
        pose.orientation.z, pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
        pub.publish(msg)
