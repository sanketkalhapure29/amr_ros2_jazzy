#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .node_common import AmrNodeBase
from .reactive_planner import WaypointController


class WaypointNavigator(AmrNodeBase):
    def __init__(self):
        super().__init__('waypoint_navigator')
        self.declare_parameter('waypoints', [4.0, 0.0])
        self.declare_parameter('waypoint_names', ['A'])
        self.declare_parameter('return_home', True)
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('v_max', 0.35)
        self.declare_parameter('w_max', 1.0)
        self.declare_parameter('goal_tol', 0.20)
        self.declare_parameter('lookahead', 1.2)
        self.declare_parameter('safety_margin', 0.10)
        self.declare_parameter('us_stop', 0.15)
        self.declare_parameter('dwell', 1.0)

        gp = self.get_parameter
        self.ctrl = WaypointController(
            self.geo, v_max=gp('v_max').value, w_max=gp('w_max').value,
            goal_tol=gp('goal_tol').value, lookahead=gp('lookahead').value,
            margin=gp('safety_margin').value, us_stop=gp('us_stop').value,
            dwell=gp('dwell').value)
        self.started = False
        self.finished_logged = False
        self.start_pose = None
        self.goals = []

        wp = list(gp('waypoints').value)
        if len(wp) < 2 or len(wp) % 2 != 0:
            raise ValueError("'waypoints' must be a flat list [x0, y0, x1, y1, ...]")
        names = list(gp('waypoint_names').value)
        self.wp_start_frame = []
        for i in range(len(wp) // 2):
            nm = names[i] if i < len(names) and names[i] else 'WP%d' % (i + 1)
            self.wp_start_frame.append((float(wp[2 * i]), float(wp[2 * i + 1]), nm))

        self.create_timer(1.0 / gp('control_rate').value, self._tick)
        self.create_timer(1.0, self._publish_markers)
        self.get_logger().info('Waypoint navigator ready: %d waypoints, waiting for sensors...'
                               % len(self.wp_start_frame))

    # ------------------------------------------------------------------ mission
    def _start_mission(self):
        x0, y0, yaw0 = self.pose
        self.start_pose = self.pose
        c, s = math.cos(yaw0), math.sin(yaw0)
        goals = []
        for (a, b, nm) in self.wp_start_frame:
            goals.append((x0 + c * a - s * b, y0 + s * a + c * b, nm))
        if self.get_parameter('return_home').value:
            goals.append((x0, y0, 'Home'))
        self.goals = goals
        self.ctrl.set_goals(goals)
        self.started = True
        self.get_logger().info('Mission started: ' + ' -> '.join(g[2] for g in goals))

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
            self._start_mission()
        dt = self.compute_dt(now)
        v, w = self.ctrl.step(self.pose, self.all_points(), self.us, dt)
        self.publish_cmd(v, w)
        self.update_trail(now)
        self.publish_status(self.ctrl.status)
        if self.ctrl.state == 'DONE' and not self.finished_logged:
            self.finished_logged = True
            self.get_logger().info('MISSION COMPLETE. Reached: ' + ', '.join(self.ctrl.reached))

    # ------------------------------------------------------------------ markers
    def _publish_markers(self):
        if not self.goals:
            return
        arr = MarkerArray()
        for i, (gx, gy, nm) in enumerate(self.goals):
            m = Marker()
            m.header.frame_id = 'odom'
            m.ns = 'waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = gx, gy, 0.1
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.25
            reached = nm in self.ctrl.reached
            m.color = ColorRGBA(r=0.1, g=0.9 if reached else 0.4, b=0.1 if reached else 0.9, a=0.9)
            arr.markers.append(m)
            t = Marker()
            t.header.frame_id = 'odom'
            t.ns = 'waypoint_names'
            t.id = i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = gx, gy, 0.5
            t.pose.orientation.w = 1.0
            t.scale.z = 0.3
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            t.text = '%d: %s' % (i + 1, nm)
            arr.markers.append(t)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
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
