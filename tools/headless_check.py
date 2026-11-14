#!/usr/bin/env python3
"""Headless (no ROS / no Gazebo) test of the navigation logic.

A 2D kinematic simulation with ray-cast LiDAR (360 rays), 4 ultrasonic sensors,
acceleration-limited differential drive and footprint-collision checking runs the SAME
controller classes the ROS nodes use.

Usage (from the workspace root):
    PYTHONPATH=src/amr_navigation python3 tools/headless_check.py [arena|branching|coverage|all]
"""
import math
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from world_specs import WORLDS, T  # noqa: E402
from amr_navigation.robot_config import RobotGeometry, US_MOUNTS, US_NAMES  # noqa: E402
from amr_navigation.sensor_utils import scan_to_points, us_to_points  # noqa: E402
from amr_navigation.reactive_planner import WaypointController  # noqa: E402
from amr_navigation.coverage_controller import CoverageController  # noqa: E402
from amr_navigation.geometry import wrap_angle  # noqa: E402

GEO = RobotGeometry()


class World:
    def __init__(self, spec):
        self.boxes = [tuple(b) for b in spec['walls']]
        self.circles = []
        segs = []
        for (cx, cy, sx, sy) in self.boxes:
            segs += self._box_segs(cx, cy, sx, sy)
        for o in spec['obstacles']:
            if o[0] == 'box':
                self.boxes.append(tuple(o[1:5]))
                segs += self._box_segs(*o[1:5])
            else:
                self.circles.append((o[1], o[2], o[3]))
                n = 24
                for i in range(n):
                    a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
                    segs.append(((o[1] + o[3] * math.cos(a0), o[2] + o[3] * math.sin(a0)),
                                 (o[1] + o[3] * math.cos(a1), o[2] + o[3] * math.sin(a1))))
        self.P = np.array([s[0] for s in segs])
        self.Q = np.array([s[1] for s in segs])
        self.R = self.Q - self.P

    @staticmethod
    def _box_segs(cx, cy, sx, sy):
        x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
        c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        return [(c[i], c[(i + 1) % 4]) for i in range(4)]

    def raycast(self, o, angles, max_r):
        d = np.column_stack((np.cos(angles), np.sin(angles)))
        w = self.P - np.array(o)
        den = d[:, 0:1] * self.R[:, 1][None, :] - d[:, 1:2] * self.R[:, 0][None, :]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[:, 0][None, :] * self.R[:, 1][None, :] - w[:, 1][None, :] * self.R[:, 0][None, :]) / den
            u = (w[:, 0][None, :] * d[:, 1:2] - w[:, 1][None, :] * d[:, 0:1]) / den
        ok = (np.abs(den) > 1e-12) & (t >= 0) & (u >= 0) & (u <= 1)
        t = np.where(ok, t, np.inf).min(axis=1)
        t[t > max_r] = np.inf
        return t

    def inside(self, x, y):
        for (cx, cy, sx, sy) in self.boxes:
            if abs(x - cx) < sx / 2 and abs(y - cy) < sy / 2:
                return True
        for (cx, cy, r) in self.circles:
            if math.hypot(x - cx, y - cy) < r:
                return True
        return False


def footprint_pts():
    pts = []
    xs = np.arange(-GEO.rear, GEO.front + 1e-9, 0.05)
    ys = np.arange(-GEO.half_width, GEO.half_width + 1e-9, 0.05)
    for x in xs:
        pts += [(x, -GEO.half_width), (x, GEO.half_width)]
    for y in ys:
        pts += [(-GEO.rear, y), (GEO.front, y)]
    return np.array(pts)


FP = footprint_pts()


class Sim:
    def __init__(self, world, spawn, yaw_err=0.0, noise=0.01, seed=1):
        self.w = world
        self.x, self.y, self.yaw = spawn[0], spawn[1], spawn[2] + yaw_err
        self.v = self.om = 0.0
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        self.collisions = 0
        self.min_dist_log = []
        self.trail = []

    def sense(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        o = (self.x + c * GEO.lidar_x, self.y + s * GEO.lidar_x)
        ang = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        r = self.w.raycast(o, ang + self.yaw, 8.0)
        r = r + self.rng.normal(0, self.noise, r.shape)
        r[(r < 0.12)] = np.inf
        pts = scan_to_points(r, -math.pi, 2 * math.pi / 360, 0.12, 8.0, GEO)
        us = {}
        for n in US_NAMES:
            mx, my, myaw = US_MOUNTS[n]
            ox, oy = self.x + c * mx - s * my, self.y + s * mx + c * my
            a = self.yaw + myaw + np.linspace(-0.2618, 0.2618, 9)
            rr = self.w.raycast((ox, oy), a, 2.0).min()
            us[n] = None if not np.isfinite(rr) else float(rr + self.rng.normal(0, 0.005))
        return pts, us

    def step(self, v_cmd, w_cmd, dt):
        dv = np.clip(v_cmd - self.v, -0.6 * dt, 0.6 * dt)
        dw = np.clip(w_cmd - self.om, -2.0 * dt, 2.0 * dt)
        self.v += dv
        self.om += dw
        self.yaw = wrap_angle(self.yaw + self.om * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for (px, py) in FP:
            if self.w.inside(self.x + c * px - s * py, self.y + s * px + c * py):
                self.collisions += 1
                break

    @property
    def pose(self):
        return (self.x, self.y, self.yaw)


def run_waypoints(name, wps, home=True, max_t=900.0):
    spec = WORLDS[name]
    sim = Sim(World(spec), spec['spawn'])
    x0, y0, yaw0 = sim.pose
    goals = [(x0 + math.cos(yaw0) * a - math.sin(yaw0) * b, y0 + math.sin(yaw0) * a + math.cos(yaw0) * b, n)
             for (a, b, n) in wps]
    if home:
        goals.append((x0, y0, 'Home'))
    ctrl = WaypointController(GEO)
    ctrl.set_goals(goals)
    dt, t = 0.05, 0.0
    last = ''
    pts, us = sim.sense()
    while t < max_t and ctrl.state != 'DONE':
        if int(round(t / dt)) % 2 == 0:
            pts, us = sim.sense()
        allp = np.vstack((pts, us_to_points(us)))
        v, w = ctrl.step(sim.pose, allp, us, dt)
        sim.step(v, w, dt)
        t += dt
        if ctrl.reached and ctrl.reached[-1] != last:
            last = ctrl.reached[-1]
            print('  t=%6.1fs reached %-12s at (%.2f, %.2f)' % (t, last, sim.x, sim.y))
    ok = ctrl.state == 'DONE' and sim.collisions == 0
    print('[%s] %s  time=%.0fs  collisions=%d  final=(%.2f,%.2f)  reached=%d/%d' % (
        name, 'PASS' if ok else 'FAIL', t, sim.collisions, sim.x, sim.y, len(ctrl.reached), len(goals)))
    return ok


def run_coverage(spawn_override=None, yaw_err=0.0, max_t=1500.0):
    spec = WORLDS['coverage']
    spawn = spawn_override or spec['spawn']
    sim = Sim(World(spec), spawn, yaw_err=yaw_err)
    ctrl = CoverageController(GEO)
    dt, t = 0.05, 0.0
    pts, us = sim.sense()
    last_state = None
    ys = []
    while t < max_t and ctrl.state not in ('DONE', 'ERROR'):
        if int(round(t / dt)) % 2 == 0:
            pts, us = sim.sense()
        allp = np.vstack((pts, us_to_points(us)))
        v, w = ctrl.step(sim.pose, allp, us, dt)
        sim.step(v, w, dt)
        t += dt
        key = (ctrl.state, ctrl.k)
        if key != last_state and ctrl.state in ('LANE', 'RETURN', 'DONE', 'REVERSE', 'ERROR'):
            print('  t=%6.1fs %-8s lane=%d pos=(%.2f,%.2f) yaw=%.1f deg' % (
                t, ctrl.state, ctrl.k, sim.x, sim.y, math.degrees(sim.yaw)))
        last_state = key
    ok = ctrl.state == 'DONE' and sim.collisions == 0
    print('[coverage] %s time=%.0fs collisions=%d lanes=%s' % (
        'PASS' if ok else 'FAIL', t, sim.collisions, ['%.2f' % l for l in ctrl.lanes]))
    print('  ' + ctrl.status)
    return ok


MISSIONS = {
    'arena': [(4.0, 0.0, 'A'), (8.0, 3.0, 'B'), (8.0, -2.5, 'C')],
    'branching': [(4.0, 0.0, 'J1'), (4.0, 2.8, 'Branch1'), (4.0, 0.0, 'J1b'), (8.0, 0.0, 'J2'),
                  (8.0, -2.8, 'Branch2'), (8.0, 0.0, 'J2b'), (11.5, 0.0, 'MainEnd')],
}

if __name__ == '__main__':
    which = sys.argv[1] if len(sys.argv) > 1 else 'all'
    res = []
    if which in ('arena', 'all'):
        res.append(run_waypoints('arena', MISSIONS['arena']))
    if which in ('branching', 'all'):
        res.append(run_waypoints('branching', MISSIONS['branching']))
    if which in ('coverage', 'all'):
        res.append(run_coverage())
        print('-- coverage, robot spawned mid-corridor and yawed 6 deg --')
        res.append(run_coverage(spawn_override=(0.0, 0.0, 0.0), yaw_err=math.radians(6)))
    print('ALL PASS' if all(res) else 'SOME FAILED')
    sys.exit(0 if all(res) else 1)
