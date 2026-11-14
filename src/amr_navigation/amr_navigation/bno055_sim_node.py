#!/usr/bin/env python3

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Bno055MagSim(Node):
    def __init__(self):
        super().__init__('bno055_mag_sim')
        self.declare_parameter('field_enu_uT', [0.0, 41.6, -14.3])
        self.declare_parameter('noise_uT', 0.3)
        self.declare_parameter('frame_id', 'imu_link')
        self.field = np.array(self.get_parameter('field_enu_uT').value, dtype=float) * 1e-6
        self.noise = float(self.get_parameter('noise_uT').value) * 1e-6
        self.frame_id = self.get_parameter('frame_id').value
        self.rng = np.random.default_rng()
        self.pub = self.create_publisher(MagneticField, 'imu/mag', 10)
        self.create_subscription(Imu, 'imu/data', self._cb, qos_profile_sensor_data)

    def _cb(self, msg):
        q = msg.orientation
        n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if n < 1e-6:
            return
        s = 1.0 / np.sqrt(n)
        r = quat_to_matrix(q.x * s, q.y * s, q.z * s, q.w * s)
        b = r.T @ self.field + self.rng.normal(0.0, self.noise, 3)
        m = MagneticField()
        m.header.stamp = msg.header.stamp
        m.header.frame_id = self.frame_id
        m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z = (float(b[0]), float(b[1]), float(b[2]))
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = Bno055MagSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
