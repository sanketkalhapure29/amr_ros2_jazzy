import math
import numpy as np

from .geometry import wrap_angle, clip
from .reactive_planner import WaypointController
from .sensor_utils import forward_clearance, side_clearances, front_us_min, rear_us_min


class CoverageMap:
    """Counts how many distinct lane passes covered each 5 cm cell (corridor frame)."""

    def __init__(self, res=0.05, x_range=(-5.0, 60.0), y_range=(-8.0, 8.0)):
        self.res = res
        self.x0 = x_range[0]
        self.y0 = y_range[0]
        nx = int((x_range[1] - x_range[0]) / res)
        ny = int((y_range[1] - y_range[0]) / res)
        self.count = np.zeros((nx, ny), dtype=np.uint8)
        self.last = np.full((nx, ny), -1, dtype=np.int16)

    def _idx(self, v, v0, n):
        return int(clip(math.floor((v - v0) / self.res), 0, n))

    def mark(self, xmin, xmax, ymin, ymax, lane_id):
        i0 = self._idx(xmin, self.x0, self.count.shape[0])
        i1 = self._idx(xmax, self.x0, self.count.shape[0])
        j0 = self._idx(ymin, self.y0, self.count.shape[1])
        j1 = self._idx(ymax, self.y0, self.count.shape[1])
        if i1 <= i0 or j1 <= j0:
            return
        cnt = self.count[i0:i1, j0:j1]
        las = self.last[i0:i1, j0:j1]
        m = las != lane_id
        cnt[m] += 1
        las[:] = lane_id

    def stats(self, xmin, xmax, ymin, ymax):
        i0 = self._idx(xmin, self.x0, self.count.shape[0])
        i1 = self._idx(xmax, self.x0, self.count.shape[0])
        j0 = self._idx(ymin, self.y0, self.count.shape[1])
        j1 = self._idx(ymax, self.y0, self.count.shape[1])
        reg = self.count[i0:i1, j0:j1]
        total = reg.size
        if total == 0:
            return 0.0, 0.0
        covered = int((reg > 0).sum())
        overlap = int((reg > 1).sum())
        cov_pct = 100.0 * covered / total
        ovl_pct = 100.0 * overlap / covered if covered else 0.0
        return cov_pct, ovl_pct


class CoverageController:
    DEFAULTS = dict(v_cruise=0.35, v_shift=0.25, v_reverse=0.12, w_max=0.9,
                    kp_turn=2.0, turn_tol=0.03, align_tol=0.02, align_trigger=0.04,
                    wall_clear=0.22, end_gap=0.18, cleaning_width=0.64, overlap=0.05,
                    k_head=2.0, k_lat=2.0, settle_time=1.0, measure_time=1.5,
                    return_home=True, lookahead=1.2, margin=0.10)

    def __init__(self, geo, **kw):
        self.geo = geo
        self.p = dict(self.DEFAULTS)
        self.p.update({k: v for k, v in kw.items() if k in self.DEFAULTS})
        self.state = 'WAIT'
        self.status = 'Starting'
        self.t_state = 0.0
        self.start_pose = None
        self.origin = (0.0, 0.0)
        self.psi0 = 0.0
        self.dr = self.dl = None
        self.lanes = []
        self.k = 0
        self.heading_k = 0.0
        self.shift = None
        self.target_yaw = 0.0
        self._align_count = 0
        self._sr, self._sl = [], []
        self.x_wall_A = None
        self.x_wall_B = None
        self.cmap = CoverageMap()
        self.home = None
        self.summary = ''

    # ------------------------------------------------------------------ helpers
    def _goto(self, state):
        self.state = state
        self.t_state = 0.0
        if state == 'MEASURE':
            self._sr, self._sl = [], []

    def _to_corr(self, x, y, yaw):
        dx, dy = x - self.origin[0], y - self.origin[1]
        c, s = math.cos(self.psi0), math.sin(self.psi0)
        return c * dx + s * dy, -s * dx + c * dy, wrap_angle(yaw - self.psi0)

    def corr_to_odom(self, xc, yc):
        c, s = math.cos(self.psi0), math.sin(self.psi0)
        return (self.origin[0] + c * xc - s * yc, self.origin[1] + s * xc + c * yc)

    @staticmethod
    def _track(xc, yc, yawc, px, py, h):
        """Lateral error (positive = left of travel direction) and heading error."""
        e = (xc - px) * (-math.sin(h)) + (yc - py) * math.cos(h)
        return wrap_angle(yawc - h), e

    def _rotate(self, yawc, target, tol=None):
        tol = self.p['turn_tol'] if tol is None else tol
        err = wrap_angle(target - yawc)
        if abs(err) < tol:
            return 0.0, 0.0, True
        w = clip(self.p['kp_turn'] * err, -self.p['w_max'], self.p['w_max'])
        if abs(w) < 0.15:
            w = math.copysign(0.15, err)
        return 0.0, w, False

    @staticmethod
    def _wall_fit(points, side):
        """Fit y = a*x + b to the nearest wall on one side (+1 left, -1 right)."""
        if points.shape[0] == 0:
            return None
        m = (points[:, 0] > 0.0) & (points[:, 0] < 3.0) & (side * points[:, 1] > 0.05)
        pts = points[m]
        if pts.shape[0] < 8:
            return None
        lat = side * pts[:, 1]
        pts = pts[lat < lat.min() + 0.4]
        if pts.shape[0] < 8 or np.ptp(pts[:, 0]) < 0.5:
            return None
        a, b = np.polyfit(pts[:, 0], pts[:, 1], 1)
        return float(a), float(b)

    def _front_clear(self, points, us):
        return min(forward_clearance(points, self.geo), front_us_min(us))

    def lane_lines(self):
        """Lane centre lines in odom frame (for visualisation)."""
        if not self.lanes or self.x_wall_A is None or self.x_wall_B is None:
            return []
        out = []
        for y in self.lanes:
            out.append((self.corr_to_odom(self.x_wall_A + self.geo.rear + self.p['end_gap'], y),
                        self.corr_to_odom(self.x_wall_B - self.geo.front - self.p['end_gap'], y)))
        return out

    # --------------------------------------------------------------- main step
    def step(self, pose, points, us, dt):
        x, y, yaw = pose
        if self.start_pose is None:
            self.start_pose = (x, y, yaw)
        self.t_state += dt
        st = self.state
        p = self.p
        v = w = 0.0

        if st == 'WAIT':
            self.status = 'Settling sensors'
            if self.t_state >= p['settle_time']:
                self._goto('MEASURE')

        elif st == 'MEASURE':
            v, w = self._do_measure(x, y, yaw, points)

        elif st == 'ALIGN':
            self.status = 'Aligning with corridor walls'
            v, w, done = self._rotate(yaw, self.target_yaw, tol=p['align_tol'])
            if done:
                self._goto('MEASURE')

        elif st == 'REVERSE':
            rear = rear_us_min(us)
            self.status = 'Reversing to corridor end A (rear ultrasonics: %.2f m)' % (
                rear if math.isfinite(rear) else -1.0)
            if rear <= p['end_gap'] or self.t_state > 60.0:
                xc, yc, _ = self._to_corr(x, y, yaw)
                gap = rear if math.isfinite(rear) else p['end_gap']
                self.x_wall_A = xc - self.geo.rear - gap
                self._begin_lane(0)
            else:
                v = -clip(0.5 * (rear - p['end_gap']) + 0.04, 0.04, p['v_reverse']) \
                    if math.isfinite(rear) else -p['v_reverse']

        elif st == 'LANE':
            v, w = self._do_lane(x, y, yaw, points, us)

        elif st == 'SHIFT_TURN1':
            xc, yc, yawc = self._to_corr(x, y, yaw)
            self.status = 'Shifting to lane %d: turning' % (self._next_lane_no())
            v, w, done = self._rotate(yawc, self.shift['dir'] * math.pi / 2.0)
            if done:
                self._goto('SHIFT_DRIVE')

        elif st == 'SHIFT_DRIVE':
            v, w = self._do_shift_drive(x, y, yaw, points, us)

        elif st == 'SHIFT_TURN2':
            xc, yc, yawc = self._to_corr(x, y, yaw)
            self.status = 'Shifting to lane %d: aligning' % (self._next_lane_no())
            v, w, done = self._rotate(yawc, self.shift['heading'])
            if done:
                after = self.shift['after']
                if after[0] == 'REVERSE':
                    self._goto('REVERSE')
                else:
                    self._begin_lane(after[1])

        elif st == 'RETURN':
            v, w = self.home.step(pose, points, us, dt)
            self.status = 'Returning home: ' + self.home.status
            if self.home.state == 'DONE':
                self._finish()

        elif st == 'DONE':
            self.status = self.summary
        elif st == 'ERROR':
            pass
        return v, w

    # --------------------------------------------------------------- measuring
    def _do_measure(self, x, y, yaw, points):
        p = self.p
        self.status = 'Measuring corridor with LiDAR'
        fr = self._wall_fit(points, -1)
        fl = self._wall_fit(points, +1)
        if fr:
            self._sr.append(fr)
        if fl:
            self._sl.append(fl)
        if self.t_state < p['measure_time']:
            return 0.0, 0.0
        if len(self._sr) < 3 or len(self._sl) < 3:
            self.status = 'ERROR: cannot see both corridor walls with LiDAR'
            self._goto('ERROR')
            return 0.0, 0.0
        ar = float(np.median([s[0] for s in self._sr]))
        br = float(np.median([s[1] for s in self._sr]))
        al = float(np.median([s[0] for s in self._sl]))
        bl = float(np.median([s[1] for s in self._sl]))
        dr = abs(br) / math.sqrt(1.0 + ar * ar)
        dl = abs(bl) / math.sqrt(1.0 + al * al)
        mis = math.atan(0.5 * (ar + al))        # rotate by +mis to become parallel to walls
        if abs(mis) > p['align_trigger'] and self._align_count < 3:
            self._align_count += 1
            self.target_yaw = yaw + mis
            self._goto('ALIGN')
            return 0.0, 0.0
        self.dr, self.dl = dr, dl
        self.psi0 = yaw
        self.origin = (x, y)
        self._plan_lanes()
        if abs(self.lanes[0]) > 0.05:
            self._begin_shift(self.lanes[0], 0.0, 0.0, ('REVERSE',), 0.0)
        else:
            self._goto('REVERSE')
        return 0.0, 0.0

    def _plan_lanes(self):
        p, hw = self.p, self.geo.half_width
        y_first = -self.dr + p['wall_clear'] + hw
        y_last = self.dl - p['wall_clear'] - hw
        span = y_last - y_first
        smax = max(0.05, p['cleaning_width'] - p['overlap'])
        if span <= 0.02:
            self.lanes = [0.5 * (y_first + y_last)]
        else:
            n = int(math.ceil(span / smax - 1e-9)) + 1
            sp = span / (n - 1)
            self.lanes = [y_first + i * sp for i in range(n)]

    # -------------------------------------------------------------------- lanes
    def _begin_lane(self, k):
        self.k = k
        self.heading_k = 0.0 if k % 2 == 0 else math.pi
        self._goto('LANE')

    def _next_lane_no(self):
        return (self.shift['after'][1] + 1) if self.shift and self.shift['after'][0] == 'LANE' else 1

    def _do_lane(self, x, y, yaw, points, us):
        p = self.p
        xc, yc, yawc = self._to_corr(x, y, yaw)
        h = self.heading_k
        fc = self._front_clear(points, us)
        # mark swept strip for coverage statistics
        if h == 0.0:
            x0, x1 = xc - self.geo.rear, xc + self.geo.front
        else:
            x0, x1 = xc - self.geo.front, xc + self.geo.rear
        cw = 0.5 * p['cleaning_width']
        self.cmap.mark(x0, x1, yc - cw, yc + cw, self.k)

        if fc <= p['end_gap'] + 0.01:
            if h == 0.0:
                self.x_wall_B = xc + self.geo.front + (fc if math.isfinite(fc) else p['end_gap'])
            if self.k >= len(self.lanes) - 1:
                self._finish_lanes()
            else:
                nk = self.k + 1
                self._begin_shift(self.lanes[nk], xc, yc, ('LANE', nk),
                                  0.0 if nk % 2 == 0 else math.pi)
            return 0.0, 0.0

        e_psi, e = self._track(xc, yc, yawc, 0.0, self.lanes[self.k], h)
        w = clip(-(p['k_head'] * e_psi + p['k_lat'] * e), -0.6, 0.6)
        left, right = side_clearances(points, self.geo)
        if left < 0.08:
            w -= 0.4
        if right < 0.08:
            w += 0.4
        v = clip(0.5 * (fc - p['end_gap']) + 0.06, 0.06, p['v_cruise']) if math.isfinite(fc) \
            else p['v_cruise']
        self.status = 'Cleaning lane %d/%d (%s) lat.err=%.3f m front=%.2f m' % (
            self.k + 1, len(self.lanes), 'A->B' if h == 0.0 else 'B->A', e,
            fc if math.isfinite(fc) else 99.0)
        return v, w

    # ------------------------------------------------------------------- shifts
    def _begin_shift(self, target_y, x_line, y_now, after, heading):
        direction = 1.0 if target_y > y_now else -1.0
        self.shift = dict(target=target_y, xline=x_line, dir=direction, after=after, heading=heading)
        self._goto('SHIFT_TURN1')

    def _do_shift_drive(self, x, y, yaw, points, us):
        p = self.p
        xc, yc, yawc = self._to_corr(x, y, yaw)
        s = self.shift
        h = s['dir'] * math.pi / 2.0
        remaining = s['dir'] * (s['target'] - yc)
        if remaining <= 0.01 or self._front_clear(points, us) < 0.06:
            self._goto('SHIFT_TURN2')
            return 0.0, 0.0
        e_psi, e = self._track(xc, yc, yawc, s['xline'], yc, h)
        w = clip(-(p['k_head'] * e_psi + p['k_lat'] * e), -0.6, 0.6)
        v = clip(0.8 * remaining + 0.05, 0.05, p['v_shift'])
        self.status = 'Shifting to lane %d: %.2f m to go' % (self._next_lane_no(), remaining)
        return v, w

    # ------------------------------------------------------------------- finish
    def _finish_lanes(self):
        if self.p['return_home'] and self.start_pose is not None:
            self.home = WaypointController(self.geo, lookahead=self.p['lookahead'],
                                           margin=self.p['margin'], dwell=0.2, v_max=0.35)
            self.home.set_goals([(self.start_pose[0], self.start_pose[1], 'Home')])
            self._goto('RETURN')
        else:
            self._finish()

    def _finish(self):
        cov, ovl = (0.0, 0.0)
        if self.x_wall_A is not None and self.x_wall_B is not None:
            cov, ovl = self.cmap.stats(self.x_wall_A, self.x_wall_B, -self.dr, self.dl)
        self.summary = ('DONE: %d lanes, corridor %.2f m wide, coverage %.1f %% (of full floor, '
                        'wall strips excluded by design), overlap %.1f %% of cleaned area'
                        % (len(self.lanes), self.dr + self.dl, cov, ovl))
        self.status = self.summary
        self._goto('DONE')
