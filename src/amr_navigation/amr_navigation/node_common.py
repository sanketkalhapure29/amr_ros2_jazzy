import math
from functools import partial

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from .geometry import quat_to_yaw
from .robot_config import RobotGeometry, US_NAMES, US_MIN_RANGE
from .sensor_utils import scan_to_points, us_to_points


class AmrNodeBase(Node):
    """Subscribes to /odom, /scan, /ultrasonic/* and offers helpers."""

    def __init__(self, name):
        super().__init__(name)
        self.geo = RobotGeometry()
        self.pose = None                    # (x, y, yaw) in odom
        self.scan_points = np.zeros((0, 2))
        self.scan_time = None
        self.us = {n: None for n in US_NAMES}
        self.first_data_time = None
        self.last_tick_time = None
        self._last_path_t = None
        self._last_status = ''

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'mission_status', 10)
        self.path_pub = self.create_publisher(Path, 'trail', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'mission_markers', 10)
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.create_subscription(Odometry, 'odom', self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self._scan_cb, qos_profile_sensor_data)
        for n in US_NAMES:
            self.create_subscription(Range, 'ultrasonic/' + n, partial(self._us_cb, n),
                                     qos_profile_sensor_data)

    # -------------------------------------------------------------- callbacks
    def _odom_cb(self, msg):
        p = msg.pose.pose
        q = p.orientation
        self.pose = (p.position.x, p.position.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _scan_cb(self, msg):
        self.scan_points = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                          msg.range_min, msg.range_max, self.geo)
        self.scan_time = self.get_clock().now()

    def _us_cb(self, name, msg):
        r = msg.range
        max_r = msg.max_range if msg.max_range > 0.0 else 2.0
        if math.isfinite(r) and US_MIN_RANGE <= r < max_r - 0.02:
            self.us[name] = float(r)
        else:
            self.us[name] = None

    # ---------------------------------------------------------------- helpers
    def all_points(self):
        """LiDAR points + ultrasonic echo points (fused obstacle set, base_link)."""
        return np.vstack((self.scan_points, us_to_points(self.us)))

    def have_data(self):
        return self.pose is not None and self.scan_time is not None

    def scan_is_fresh(self, now, timeout=1.0):
        return (now - self.scan_time).nanoseconds * 1e-9 < timeout

    def publish_cmd(self, v, w):
        m = Twist()
        m.linear.x = float(v)
        m.angular.z = float(w)
        self.cmd_pub.publish(m)

    def compute_dt(self, now):
        if self.last_tick_time is None:
            dt = 0.05
        else:
            dt = (now - self.last_tick_time).nanoseconds * 1e-9
        self.last_tick_time = now
        return min(max(dt, 0.001), 0.2)

    def update_trail(self, now):
        t = now.nanoseconds * 1e-9
        if self._last_path_t is not None and t - self._last_path_t < 0.25:
            return
        self._last_path_t = t
        ps = PoseStamped()
        ps.header.frame_id = 'odom'
        ps.header.stamp = now.to_msg()
        ps.pose.position.x = self.pose[0]
        ps.pose.position.y = self.pose[1]
        ps.pose.orientation.w = 1.0
        self.path.poses.append(ps)
        if len(self.path.poses) > 6000:
            self.path.poses.pop(0)
        self.path.header.stamp = now.to_msg()
        self.path_pub.publish(self.path)

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        if text != self._last_status:
            # log only when the text category changes noticeably (avoid flooding)
            key = text.split('dist=')[0].split('lat.err')[0].split('m to go')[0]
            if key != self._last_status:
                self.get_logger().info(text)
                self._last_status = key
