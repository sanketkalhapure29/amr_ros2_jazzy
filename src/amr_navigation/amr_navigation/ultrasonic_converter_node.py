#!/usr/bin/env python3
from functools import partial

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range

from .robot_config import US_NAMES, US_MIN_RANGE, US_MAX_RANGE


class UltrasonicConverter(Node):
    def __init__(self):
        super().__init__('ultrasonic_converter')
        self._us_pubs = {}
        for n in US_NAMES:
            self._us_pubs[n] = self.create_publisher(Range, 'ultrasonic/' + n, 10)
            self.create_subscription(LaserScan, 'ultrasonic/%s/scan' % n,
                                     partial(self._cb, n), qos_profile_sensor_data)

    def _cb(self, name, msg):
        r = np.asarray(msg.ranges, dtype=float)
        ok = np.isfinite(r) & (r >= US_MIN_RANGE) & (r <= US_MAX_RANGE)
        out = Range()
        out.header = msg.header
        out.header.frame_id = 'us_%s_link' % name
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = 0.5236
        out.min_range = float(US_MIN_RANGE)
        out.max_range = float(US_MAX_RANGE)
        out.range = float(r[ok].min()) if ok.any() else float('inf')
        self._us_pubs[name].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicConverter()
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
