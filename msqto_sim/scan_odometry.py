"""Scan-to-scan odometry from the four horizontal ToF sensors (archive/docs/9_curved_world.md).

The wall estimator of guide 4 measures position only from flat, axis-aligned walls;
round or curved surfaces (pillars, cones, a curved wall) give it nothing. This matches
the horizontal ToF points of each frame against the last few frames instead, so ANY
surface shape gives odometry:

  keyframe   every kf_dist of travel (or when matching gets poor), the points of the last
             window_s of frames, placed where the estimator thought the drone was when it
             took them, relative to the drone's estimated position now: a small local
             map (~15 frames x ~16 points). Each point's normal is a line fitted to
             its neighbours from at least two different beams (a short tangent), so a
             curved surface is a chain of short tangents.
  match      each new frame's points (rotated by the IMU yaw, so translation only)
             against that map: point-to-line ICP, a few Gauss-Newton steps from the
             estimator's predicted displacement.
  result     displacement d since the keyframe and its covariance sigma^2 (sum n n^T)^-1.
             A direction with no information (along a straight corridor: every normal
             points across it) has a huge variance and is not reported.

The estimator applies d as "position - position at keyframe = d" (a cloned state in its
Kalman filter, tof_estimate.AxisFilter), so wall fixes and scan matches never fight.
Pure Python, no numpy.
"""
import math
from collections import deque
from dataclasses import dataclass


@dataclass
class ScanOdomConfig:
    max_range: float = 2.0      # m, horizontal points further away are not used
    window_s: float = 0.5       # s of frames that make a keyframe's map
    kf_dist: float = 0.3        # m of travel from the keyframe -> new keyframe
    kf_time: float = 3.0        # s: new keyframe at least this often while moving
    match_dist: float = 0.15    # m, a point further than this from the map is not matched
    normal_radius: float = 0.1  # m, neighbours used for a map point's normal: within this, or
    normal_frac: float = 0.22   # ...this fraction of its range (zone columns spread with range)
    line_rms: float = 0.015     # m, neighbours further off a straight line than this: a corner
    sigma: float = 0.03         # m, one point-to-line residual (1 cm noise + map / normal error;
                                # residuals of one frame are correlated, so larger than the noise)
    max_std: float = 0.04       # m, an axis is only reported if its std is below this
    min_matches: int = 3        # matched points needed (the variance check guards weak matches)
    iterations: int = 6


class ScanOdometry:
    CELL = 0.15

    def __init__(self, cfg=None):
        self.cfg = cfg or ScanOdomConfig()
        self.history = deque()          # (t, est_xy, [(x, y, beam tag)] relative to the drone)
        self.map = None                 # [(x, y, nx, ny)] relative to the keyframe position
        self.grid = {}
        self.kf_pos = None
        self.kf_t = None
        self.last = None                # last successful match (dx, dy), or None
        self.info = ''                  # why the last match failed (for logs / debugging)

    # ------------------------------------------------------------ map
    def add_frame(self, t, est_xy, lines):
        """Remember a frame (after the estimator's update): est_xy its estimated position,
        lines one list of points per sensor (relative to the drone, rotated into the
        world's axes). Each point is tagged with its sensor and beam direction, so that a
        normal is never fitted to one beam's hits alone (see make_keyframe)."""
        out = []
        for s_idx, pts in enumerate(lines):
            for x, y in pts:
                out.append((x, y, (s_idx, round(math.degrees(math.atan2(y, x)) / 6.0))))
        self.history.append((t, est_xy, out))
        while self.history and self.history[0][0] < t - self.cfg.window_s:
            self.history.popleft()

    def need_keyframe(self, t, est_xy):
        if self.map is None:
            return True
        moved = math.dist(est_xy, self.kf_pos)
        return moved >= self.cfg.kf_dist or (t - self.kf_t >= self.cfg.kf_time and moved > 0.05) \
            or self.last is None

    def make_keyframe(self, t, est_xy):
        """The map: the last window_s of frames relative to the drone's position now, each
        point with a normal fitted to its neighbours. The neighbours must come from at
        least two different beams: one beam's hits over several frames lie along the beam
        (the hit slides as the range changes), and a line fitted to them points the wrong
        way; near a room corner it is worse, as the hit slides along WITH the drone."""
        c = self.cfg
        pts = []
        for _, (hx, hy), frame in self.history:
            ox, oy = hx - est_xy[0], hy - est_xy[1]
            pts.extend((ox + x, oy + y, tag) for x, y, tag in frame)
        grid = {}
        for p in pts:
            grid.setdefault(self._cell(p), []).append(p)
        out = []
        for p in pts:
            dist = math.hypot(p[0], p[1])
            rad = max(c.normal_radius, c.normal_frac * dist)
            r2 = rad * rad
            nb = [q for q in self._near(grid, p, rad) if (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2 <= r2]
            if len(nb) < 3 or len({q[2] for q in nb}) < 2:
                continue
            mx = sum(q[0] for q in nb) / len(nb)
            my = sum(q[1] for q in nb) / len(nb)
            sxx = sum((q[0] - mx) ** 2 for q in nb)
            syy = sum((q[1] - my) ** 2 for q in nb)
            sxy = sum((q[0] - mx) * (q[1] - my) for q in nb)
            th = 0.5 * math.atan2(2 * sxy, sxx - syy)            # direction of largest spread
            lam_small = 0.5 * (sxx + syy) - math.hypot(0.5 * (sxx - syy), sxy)
            if lam_small / len(nb) > c.line_rms ** 2:            # not a line: a corner
                continue
            if dist > 1e-6 and abs(math.cos(th) * p[0] + math.sin(th) * p[1]) / dist > 0.8:
                continue                                         # still along the beam
            out.append((p[0], p[1], -math.sin(th), math.cos(th)))
        self.map = out
        self.grid = {}
        for m in out:
            self.grid.setdefault(self._cell(m), []).append(m)
        self.kf_pos, self.kf_t = tuple(est_xy), t
        self.last = (0.0, 0.0)          # a fresh keyframe needs one good match before it may be replaced
        return len(out)

    # ------------------------------------------------------------ match
    def match(self, pts, guess):
        """Displacement since the keyframe for this frame's points (relative to the drone,
        world axes), starting from `guess` (dx, dy). Returns (dx, dy, var_x, var_y) with
        var None for an unobservable axis, or None if the match failed."""
        c = self.cfg
        self.info = 'no map / few points'
        if not self.map or len(pts) < c.min_matches:
            self.last = None
            return None
        tx, ty = guess
        d2max = c.match_dist ** 2
        for _ in range(c.iterations):
            hxx = hxy = hyy = bx = by = 0.0
            n = 0
            for px, py in pts:
                qx, qy = px + tx, py + ty
                best, bd = None, d2max
                for m in self._near(self.grid, (qx, qy)):
                    d2 = (m[0] - qx) ** 2 + (m[1] - qy) ** 2
                    if d2 < bd:
                        best, bd = m, d2
                if best is None:
                    continue
                mx, my, nx, ny = best
                r = nx * (qx - mx) + ny * (qy - my)
                hxx += nx * nx
                hxy += nx * ny
                hyy += ny * ny
                bx += nx * r
                by += ny * r
                n += 1
            if n < c.min_matches:
                self.info = f'{n} matches'
                self.last = None
                return None
            # Solve (H + eps I) step = -b. The small eps keeps a direction with no
            # information (along a straight corridor) at the guess instead of sliding; the
            # variance check below then decides which directions are reported at all.
            eps = 1e-3 * (hxx + hyy) + 1e-9
            ax, ay = hxx + eps, hyy + eps
            det = ax * ay - hxy * hxy
            dx = -(ay * bx - hxy * by) / det
            dy = -(-hxy * bx + ax * by) / det
            tx += dx
            ty += dy
            if dx * dx + dy * dy < 1e-8:
                break
        det = hxx * hyy - hxy * hxy
        s2 = c.sigma ** 2
        if det > 1e-12:
            vx, vy = s2 * hyy / det, s2 * hxx / det
        else:
            vx = vy = math.inf
        vx = vx if vx <= c.max_std ** 2 else None
        vy = vy if vy <= c.max_std ** 2 else None
        if vx is None and vy is None:
            # a straight corridor: only the cross direction, reported per axis if aligned
            vx = s2 / hxx if hxx > 0 and abs(hxy) < 0.1 * hxx and s2 / hxx <= c.max_std ** 2 else None
            vy = s2 / hyy if hyy > 0 and abs(hxy) < 0.1 * hyy and s2 / hyy <= c.max_std ** 2 else None
            if vx is None and vy is None:
                self.info = f'unobservable n={n} H=({hxx:.1f},{hxy:.1f},{hyy:.1f})'
                self.last = None
                return None
        self.info = f'ok n={n}'
        self.last = (tx, ty)
        return tx, ty, vx, vy

    # ------------------------------------------------------------ grid
    def _cell(self, p):
        return (math.floor(p[0] / self.CELL), math.floor(p[1] / self.CELL))

    def _near(self, grid, p, radius=None):
        cx, cy = self._cell(p)
        k = 1 if radius is None else max(1, math.ceil(radius / self.CELL))
        for i in range(cx - k, cx + k + 1):
            for j in range(cy - k, cy + k + 1):
                yield from grid.get((i, j), ())
