import math
import numpy as np

from .geometry import wrap_angle, clip
from .sensor_utils import front_us_min, rear_us_min, rear_clearance


class ReactivePlanner:
    def __init__(self, geo, margin=0.10, lookahead=1.2, step_deg=5.0, hysteresis=0.35):
        self.geo = geo
        self.margin = margin
        self.lookahead = lookahead
        self.hysteresis = hysteresis
        self.phis = np.deg2rad(np.arange(-180.0, 180.0, step_deg))
        self._c = np.cos(self.phis)[:, None]
        self._s = np.sin(self.phis)[:, None]
        self.prev_world = None

    def free_distances(self, points):
        """Free travel distance (<= lookahead) for each candidate heading (robot frame)."""
        k = self.phis.size
        if points.shape[0] == 0:
            return np.full(k, self.lookahead)
        g = self.geo
        px = points[:, 0][None, :]
        py = points[:, 1][None, :]
        s = px * self._c + py * self._s          # distance along heading
        d = -px * self._s + py * self._c         # lateral offset from heading line
        thr = np.where(s > g.front, g.half_width + self.margin, g.half_width + 0.02)
        blocked = (s > -g.rear) & (s < g.front + self.lookahead) & (np.abs(d) < thr)
        dist = np.where(blocked, np.maximum(s - g.front, 0.0), np.inf)
        return np.minimum(dist.min(axis=1), self.lookahead)

    def choose(self, points, yaw, goal_bearing, goal_dist):
        """Return (phi_rel, free_distance, heading_is_clear)."""
        free = self.free_distances(points)
        req = min(self.lookahead, max(goal_dist, 0.25))
        world = self.phis + yaw
        dev_goal = np.abs(np.arctan2(np.sin(world - goal_bearing), np.cos(world - goal_bearing)))
        ok = free >= req - 1e-9
        if ok.any():
            cost = dev_goal.copy()
            if self.prev_world is not None:
                dev_prev = np.abs(np.arctan2(np.sin(world - self.prev_world),
                                             np.cos(world - self.prev_world)))
                cost = cost + self.hysteresis * dev_prev
            cost = np.where(ok, cost, np.inf)
            i = int(np.argmin(cost))
        else:
            i = int(np.argmax(free - 0.1 * dev_goal))
        self.prev_world = wrap_angle(float(world[i]))
        return float(self.phis[i]), float(free[i]), bool(ok.any())


class WaypointController:
    """Drives through a list of goals (odom frame) with obstacle avoidance."""

    DEFAULTS = dict(v_max=0.35, w_max=1.0, kp_w=1.8, rot_thresh=0.8, goal_tol=0.20,
                    lookahead=1.2, margin=0.10, us_stop=0.15, dwell=1.0,
                    stuck_time=45.0, stuck_progress=0.3)

    def __init__(self, geo, **kw):
        self.geo = geo
        self.p = dict(self.DEFAULTS)
        self.p.update({k: v for k, v in kw.items() if k in self.DEFAULTS})
        self.planner = ReactivePlanner(geo, margin=self.p['margin'], lookahead=self.p['lookahead'])
        self.goals = []
        self.idx = 0
        self.state = 'IDLE'      # IDLE, RUN, DWELL, RECOVER, DONE
        self.status = 'IDLE'
        self.reached = []
        self._timer = 0.0
        self._rec_t = 0.0
        self._best = None
        self._t_noprog = 0.0

    def set_goals(self, goals):
        """goals: list of (x, y, name) in odom frame."""
        self.goals = list(goals)
        self.idx = 0
        self.reached = []
        self.state = 'RUN' if self.goals else 'DONE'
        self._best = None
        self._t_noprog = 0.0

    def step(self, pose, points, us, dt):
        p = self.p
        x, y, yaw = pose
        if self.state in ('IDLE', 'DONE'):
            return 0.0, 0.0
        if self.state == 'DWELL':
            self._timer -= dt
            if self._timer <= 0.0:
                self.idx += 1
                if self.idx >= len(self.goals):
                    self.state = 'DONE'
                    self.status = 'DONE: all waypoints reached'
                else:
                    self.state = 'RUN'
                    self._best = None
                    self._t_noprog = 0.0
            return 0.0, 0.0
        if self.state == 'RECOVER':
            return self._recover(points, us, dt)

        gx, gy, name = self.goals[self.idx]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < p['goal_tol']:
            self.reached.append(name)
            self.state = 'DWELL'
            self._timer = p['dwell']
            self.status = 'Reached %s' % name
            return 0.0, 0.0

        if self._best is None or dist < self._best - p['stuck_progress']:
            self._best = dist
            self._t_noprog = 0.0
        else:
            self._t_noprog += dt
            if self._t_noprog > p['stuck_time']:
                self.state = 'RECOVER'
                self._rec_t = 0.0
                self.status = 'Recovering (no progress)'
                return 0.0, 0.0

        bearing = math.atan2(dy, dx)
        phi, free, clear = self.planner.choose(points, yaw, bearing, dist)
        w = clip(p['kp_w'] * phi, -p['w_max'], p['w_max'])
        if abs(phi) > p['rot_thresh'] or (not clear and free < 0.12):
            v = 0.0
        else:
            v = min(p['v_max'], 0.6 * free + 0.05, 0.7 * dist + 0.05)
            v *= max(0.25, math.cos(phi))
        if v > 0.0 and front_us_min(us) < p['us_stop']:
            v = 0.0
        detour = abs(wrap_angle(phi - wrap_angle(bearing - yaw))) > 0.2
        self.status = '-> %s (%d/%d) dist=%.2f m%s' % (
            name, self.idx + 1, len(self.goals), dist, ' [AVOIDING]' if detour else '')
        return v, w

    def _recover(self, points, us, dt):
        self._rec_t += dt
        rc = min(rear_clearance(points, self.geo), rear_us_min(us))
        v = w = 0.0
        if self._rec_t < 1.5 and rc > 0.3:
            v = -0.12                                   # back off (rear ultrasonics clear)
        else:
            free = self.planner.free_distances(points)
            phi = float(self.planner.phis[int(np.argmax(free))])
            w = clip(1.5 * phi, -0.8, 0.8)              # turn towards most open direction
        if self._rec_t > 4.0:
            self.state = 'RUN'
            self._best = None
            self._t_noprog = 0.0
        return v, w
