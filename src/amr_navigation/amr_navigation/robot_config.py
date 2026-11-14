import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotGeometry:
    front: float = 0.375        # axle -> front edge of chassis [m]
    rear: float = 0.075         # axle -> rear edge of chassis [m]
    half_width: float = 0.32    # half of overall width incl. wheels [m]
    lidar_x: float = 0.25       # LiDAR position in base_link [m]
    lidar_y: float = 0.0


US_NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')

# (x, y, yaw) of each ultrasonic sensor in base_link
US_MOUNTS = {
    'front_left': (0.38, 0.22, 0.35),
    'front_right': (0.38, -0.22, -0.35),
    'rear_left': (-0.08, 0.22, math.pi - 0.35),
    'rear_right': (-0.08, -0.22, math.pi + 0.35),
}
US_MIN_RANGE = 0.03
US_MAX_RANGE = 2.0
