#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .coverage_controller import CoverageController
from .node_common import AmrNodeBase


class CoverageNavigator(AmrNodeBase):
    def __init__(self):
        super().__init__('coverage_navigator')
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('v_cruise', 0.35)
        self.declare_parameter('v_shift', 0.25)
        self.declare_parameter('wall_clear', 0.22)
        self.declare_parameter('end_gap', 0.18)
        self.declare_parameter('cleaning_width', 0.64)
        self.declare_parameter('overlap', 0.05)
        self.declare_parameter('return_home', True)
        gp = self.get_parameter
        self.ctrl = CoverageController(
            self.geo, v_cruise=gp('v_cruise').value, v_shift=gp('v_shift').value,
            wall_clear=gp('wall_clear').value, end_gap=gp('end_gap').value,
            cleaning_width=gp('cleaning_width').value, overlap=gp('overlap').value,
            return_home=gp('return_home').value)
        self.started = False
        self.done_logged = False
        self.create_timer(1.0 / gp('control_rate').value, self._tick)
        self.create_timer(1.0, self._publish_lanes)
        self.get_logger().info('Coverage navigator ready, waiting for sensors...')

    def _tick(self):
        if not self.have_data():
            return
        now = self.get_clock().now()
        if not self.scan_is_fresh(now):
            self.publish_cmd(0.0, 0.0)
            return
        if self.first_data_time is None:
            self.first_data_time = now
        if not self.started:
            if (now - self.first_data_time).nanoseconds * 1e-9 < self.get_parameter('start_delay').value:
                return
            self.started = True
            self.get_logger().info('Coverage mission started')
        dt = self.compute_dt(now)
        v, w = self.ctrl.step(self.pose, self.all_points(), self.us, dt)
        self.publish_cmd(v, w)
        self.update_trail(now)
        self.publish_status(self.ctrl.status)
        if self.ctrl.state in ('DONE', 'ERROR') and not self.done_logged:
            self.done_logged = True
            self.get_logger().info(self.ctrl.status)

    def _publish_lanes(self):
        lines = self.ctrl.lane_lines()
        if not lines:
            return
        m = Marker()
        m.header.frame_id = 'odom'
        m.ns = 'lanes'
        m.id = 0
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.03
        m.color = ColorRGBA(r=0.1, g=0.8, b=1.0, a=0.9)
        for (p0, p1) in lines:
            m.points.append(Point(x=p0[0], y=p0[1], z=0.03))
            m.points.append(Point(x=p1[0], y=p1[1], z=0.03))
        arr = MarkerArray()
        arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = CoverageNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_cmd(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
