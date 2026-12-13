"""ToF-only state estimate (guide 4): position and velocity from the six ToF sensors
and the IMU's attitude. No ground-truth position, no optical flow, no map file.

What the real drone has, and what this uses of it:
  * IMU (Betaflight's attitude): roll, pitch, yaw. From the bridge packet only the
    time and the attitude are used; Gazebo's position and velocity are thrown away
    (kept for logging only, as true_state()).
  * six VL53L5CX ToF sensors, 4 x 4 zones each = 96 distances, 30 times a second.

How it works, each time a ToF frame arrives:

 1. Hit points. Every zone is a ray with a known direction (mounting + zone angle,
    rotated by the IMU attitude). range x direction + sensor position = the 3-D point
    the ray hit, relative to the drone.
 2. Walls (planes). The world is assumed to be made of flat walls lined up with the
    x / y axes, plus the floor (z = 0, known). A hit point lying on a known wall says
    where the drone is along that wall's axis: drone_x = wall_x - (hit_x relative to
    the drone). So a side wall fixes y, an end wall fixes x, the floor fixes height.
    Rays are tilted, so this uses the true perpendicular distance, not the raw range:
    a wall 0.5 m away seen by a ray 22.5 deg off reads 0.54 m.
 3. Learning walls (a tiny 1-D SLAM). A hit pattern that is flat (several zones
    agree on the same x or y) and belongs to no known wall is a new wall; it is placed
    using the current position estimate. At take-off this finds the side walls and
    the wall behind; flying down a corridor, the end wall comes into range (4 m) and
    is learned while the back wall still pins x, so x is handed over without a jump.
 4. Kalman filter per axis, state [position, velocity, unmodelled acceleration]:
      predict  a = g tan(tilt) from the IMU (ANGLE mode tilts to accelerate), rotated
               into the world by the yaw; integrates to velocity and position.
      correct  with each wall's position measurement. Velocity is never measured
               directly: the filter infers it from how the wall distances change,
               smoothed by the motion model (raw differences of 1 cm noise at 30 Hz
               would be 0.3 m/s of noise).
    Measurements that disagree with the prediction by more than `gate` sigmas are
    rejected (a person walking past, a ray clipping a doorway). If an axis rejects
    everything for resync_s (2 s), the filter re-synchronises to the measurements.
 5. Not every surface is a flat wall (archive/docs/9_curved_world.md: pillars, cones, a
    curved wall). Three checks keep them out:
      * per frame, a wall's measurement uses only the largest cluster of one sensor's
        zones agreeing to within flat_tol (3 cm) (optionally spanning meas_width);
      * a new wall must be flat over learn_width (30 cm) or 3 of 4 columns: a cylinder
        or a slanted facet never is;
      * a learned wall that keeps disagreeing while another wall on its axis agrees is
        forgotten (drop_after frames).
    Curved surfaces then give no measurements at all: that axis runs on the IMU
    motion model there (its std grows), and graph SLAM corrects what drift results.
 6. Optional (scan_odom): scan-to-scan odometry, msqto_sim/scan_odometry.py. ICP of the
    horizontal points against a keyframe map gives "moved d since the keyframe", applied
    to a cloned keyframe state in each axis filter; works on any surface shape.

Frame: x = 0 at the take-off point, y = 0 on the centre line between the two side
walls seen at take-off (or the take-off point if there are not two), z = height of
base_link above the floor. Put the drone at the corridor's centre at the world origin
(worlds/corridor.sdf does) and this frame is the Gazebo world frame, so the log's
x/y/z (estimate) and true_x/y/z (Gazebo) compare directly.

Limits: walls must be flat and axis-aligned and extend beyond what
the sensors see (planes are infinite here); with no wall in range on an axis, that
axis drifts on the motion model alone (the std grows; est_std_* in the log); a long
featureless corridor has no x information except its end walls. Graph SLAM and the
map EKF on top correct the drift that results (docs/3_localization_and_slam.md).
"""
import csv
import math
import statistics
import threading
from dataclasses import dataclass

from .scan_odometry import ScanOdometry
from .tof import DIRECTIONS
from .tof_model import PARAMS, sensor_rays

G = 9.81
HORIZONTAL = ('front', 'back', 'left', 'right')


@dataclass
class ToFEstimatorConfig:
    sigma_acc_xy: float = 0.6   # m/s^2, how wrong the tilt -> acceleration model may be
    sigma_acc_z: float = 1.5    # m/s^2, vertical: no thrust model, so mostly guessed
    sigma_bias: float = 0.1     # m/s^2 per sqrt(s), drift of the unmodelled acceleration (drag, trim)
    sigma_meas: float = 0.015   # m, one wall's position measurement (1 cm sensor noise, median of zones)
    gate: float = 4.0           # sigmas: measurements further off are rejected
    plane_tol: float = 0.15     # m, at most this far from a known wall and a hit still belongs to it
                                # (the tolerance used is 3 cm + 3 sigma of the position + 1 % of range)
    learn_spread: float = 0.04  # m, a new wall needs zones agreeing to within this
    min_zones: int = 3          # ...and at least this many of them
    learn_margin: float = 0.06  # m per m of range: a hit this close to a known wall is never used to
                                # learn a NEW wall (covers ~3.5 deg of attitude error)
    rest_z: float = 0.029       # m, base_link height when standing on the floor (model geometry)
    # Non-flat surfaces (cylinders, cones, curved walls; archive/docs/9_curved_world.md):
    flat_tol: float = 0.03      # m, zones of one sensor on one wall must agree to within this; the
                                # largest such cluster is used, the rest (a pillar's edge) dropped
    learn_width: float = 0.3    # m, a new wall's agreeing zones must span this wide (or 3 of 4 columns):
                                # a cylinder or a slanted facet is never flat that wide; a far end wall
                                # seen by only 2 columns still is (2 columns at 4 m span 0.8 m)
    resync_s: float = 2.0       # s, every wall on an axis rejected this long -> the filter is lost and
                                # re-synchronises to the walls (shorter: snaps onto a passing pillar)
    meas_width: float = 0.0     # m (0 = off), a wall measurement's agreeing zones must span this wide (or 3
                                # columns). Off: the narrow corridor's back wall is often 1 column wide
    learn_far: float = 1.8      # m, ...and with only 2 columns it must be at least this far away (a far
                                # end wall); nearer, 2 flat-looking columns may be a cylinder's front
    extent_margin: float = 0.25 # m, a wall only explains hits within this of the stretch of it seen so
                                # far (walls are finite: a short flat patch of a cylinder or a curved
                                # wall must not "explain" hits on a cone 1 m further along)
    confirm_len: float = 0.6    # m, a learned wall is only used once this much of it has been seen
                                # flat (within flat_tol): real walls get there at once or after a few
                                # cm of flight, the flat-looking front of a cylinder or cone never
    merge_tol: float = 0.08     # m, a new wall this close to a known parallel one extends it instead
    scan_odom: bool = False     # scan-to-scan odometry (msqto_sim/scan_odometry.py): ICP of the
                                # horizontal ToF points against the last frames; works on any shape.
                                # Opt-in (--scan-odom True): see archive/docs/9_curved_world.md, section 5
    lost_tol: float = 1.0       # m, an axis whose walls have matched nothing for resync_s although its
                                # sensors see something (the estimate drifted further than plane_tol
                                # from every wall, so nothing is matched, rejected or learned) is
                                # lost: its walls then match hits up to this far off (and this far
                                # beyond the stretch seen) until one is accepted again
    wall_yaw: bool = False      # correct the IMU heading from straight walls (msqto_sim/wall_heading.py):
                                # the gyro's bias wanders after the ground calibration (~0.03 deg/s in the
                                # simulated IMU, 11 deg in flight 20261207_110142), and every wall
                                # measurement is turned into the world by this heading
    wall_yaw_gain: float = 0.02 # per frame with walls: fraction of the wall heading's disagreement
                                # applied (a few seconds' time constant at the ToF rate)
    wall_yaw_range: float = 1.5 # m, zones further than this are not used for the wall directions
    test_gyro_bias_dps: float = 0.0  # test only: a constant gyro bias added to the IMU heading guide 4
                                # reads (deg/s since the first reading), before the wall correction,
                                # like a real gyro's (fly.py --gyro-bias-dps puts it here)
    drop_after: int = 0         # (0 = off) a learned wall rejected this many frames in a row while
                                # another on its axis is accepted is forgotten. Off: it also dropped
                                # good walls seen far away through gaps


class AxisFilter:
    """Kalman filter on one axis: x = [position, velocity, unmodelled acceleration,
    position at the last scan keyframe]. The 4th state is a copy ("clone") of the position
    taken when a scan-odometry keyframe is made; it never moves by itself, so a scan match
    "moved d since the keyframe" is the exact measurement  position - clone = d."""

    N = 4

    def __init__(self, p0, var_p, sigma_acc, sigma_bias):
        self.x = [p0, 0.0, 0.0, p0]
        self.P = [[var_p, 0, 0, var_p], [0, 0.01, 0, 0], [0, 0, 0.04, 0], [var_p, 0, 0, var_p]]
        self.sa, self.sb = sigma_acc, sigma_bias
        self.reject_since = None    # time the current run of rejected measurements began

    def predict(self, dt, a):
        if dt <= 0:
            return
        p, v, b, c = self.x
        acc = a + b
        self.x = [p + v * dt + 0.5 * acc * dt * dt, v + acc * dt, b, c]
        F = [[1, dt, 0.5 * dt * dt, 0], [0, 1, dt, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
        g = [0.5 * dt * dt, dt, 0.0, 0.0]           # how acceleration noise enters
        n = self.N
        FP = [[sum(F[i][k] * self.P[k][j] for k in range(n)) for j in range(n)] for i in range(n)]
        self.P = [[sum(FP[i][k] * F[j][k] for k in range(n)) + g[i] * g[j] * self.sa ** 2
                   for j in range(n)] for i in range(n)]
        self.P[2][2] += self.sb ** 2 * dt

    def clone(self):
        """New keyframe: the 4th state becomes a copy of the position."""
        self.x[3] = self.x[0]
        for j in range(self.N):
            self.P[3][j] = self.P[0][j]
        for i in range(self.N):
            self.P[i][3] = self.P[i][0]
        self.P[3][3] = self.P[0][0]

    def _apply(self, H, y, S):
        n = self.N
        PH = [sum(self.P[i][k] * H[k] for k in range(n)) for i in range(n)]
        K = [v / S for v in PH]
        self.x = [self.x[i] + K[i] * y for i in range(n)]
        self.P = [[self.P[i][j] - K[i] * PH[j] for j in range(n)] for i in range(n)]

    def update(self, z, sigma, gate, t=None, resync_s=2.0):
        """Correct with a position measurement z (+- sigma) at time t. False if rejected."""
        y = z - self.x[0]
        S = self.P[0][0] + sigma ** 2
        if abs(y) > gate * math.sqrt(S):
            # Every measurement on this axis rejected for resync_s: the filter is lost, trust
            # the measurements again. Not sooner: a pillar or a person passing the sensor
            # disagrees for a second or so, and snapping onto it is a jump of its size.
            if self.reject_since is None:
                self.reject_since = t
            if t is None or t - self.reject_since < resync_s:
                return False
            self.P[0][0] += y * y
            S = self.P[0][0] + sigma ** 2
        self.reject_since = None
        self._apply([1, 0, 0, 0], y, S)
        return True

    def update_relative(self, d, sigma, gate):
        """Correct with "moved d (+- sigma) since the keyframe" (scan odometry)."""
        y = d - (self.x[0] - self.x[3])
        S = self.P[0][0] - 2 * self.P[0][3] + self.P[3][3] + sigma ** 2
        if abs(y) > gate * math.sqrt(S):
            return False
        self._apply([1, 0, 0, -1], y, S)
        return True

    @property
    def std(self):
        return math.sqrt(max(0.0, self.P[0][0]))


@dataclass
class Plane:
    axis: int          # 0 = x, 1 = y, 2 = z
    coord: float       # where it is along that axis (estimator frame)
    facing: int        # +1: rays travelling in +axis hit it, -1: rays travelling in -axis
    name: str
    var: float = 0.0   # uncertainty of coord (m^2): 0 = exact (the floor); learned walls start
                       # with the position uncertainty at the moment they were learned
    bad: int = 0       # frames in a row this wall disagreed while another on its axis agreed
    confirmed: bool = True  # used for the position only once confirmed (see confirm_len)
    lo: float = -math.inf   # stretch of the wall seen so far, along the other horizontal axis
    hi: float = math.inf    # (x walls: y range; y walls: x range); the floor is unbounded


class ToFEstimator:
    """State source for Flight (same .start() / .get() / .true_state() as NoisyTruth)."""

    LOG_COLUMNS = ['est_std_x', 'est_std_y', 'est_std_z', 'est_walls', 'est_rejected', 'est_scan', 'est_lost']

    def __init__(self, tof, imu=None, cfg=None):
        from .bf_link import GroundTruth
        self.tof = tof
        self.imu = imu or GroundTruth()
        self.imu_cols = list(getattr(self.imu, 'LOG_COLUMNS', []))     # e.g. ros2_attitude.Ros2Attitude
        self.LOG_COLUMNS = ToFEstimator.LOG_COLUMNS + self.imu_cols
        self.cfg = cfg or ToFEstimatorConfig()
        self.lock = threading.Lock()
        self.f = None                   # [AxisFilter x, y, z] once initialised
        self.planes = [Plane(2, 0.0, -1, 'floor')]
        self.seen = {}                  # sensor -> last frame number processed
        self.t = None                   # time of the last prediction (IMU clock)
        self.last_tof_t = None          # IMU-clock time of the last ToF frame
        self.used = 0                   # walls used in the last update
        self.rejected = 0               # measurements rejected in the last update
        self.dropped = 0                # learned walls forgotten as not flat (total)
        self.lost = [False, False]      # x / y: no wall matched for resync_s (lost_tol)
        self.unmatched_since = [None, None]
        self.lost_count = 0             # times an axis was declared lost (total)
        self.zone_log = []              # (t, roll, pitch, yaw, true x, true y, {sensor: zones}) per get(): save()
        self.scan = ScanOdometry() if self.cfg.scan_odom else None
        self.scan_used = 0              # axes the last scan match corrected (log)
        self.yaw_off = 0.0              # rad, added to the IMU heading (wall_yaw)
        self.wall_yaw_n = 0             # wall headings applied (total)
        self.bias_t0 = None             # first IMU time (test_gyro_bias_dps)
        if self.cfg.wall_yaw:
            from .frames import FrameExtractor
            self.yaw_extractor = FrameExtractor(max_range=self.cfg.wall_yaw_range)
        if self.scan:
            from .frames import FrameExtractor
            self.extractor = FrameExtractor(max_range=self.scan.cfg.max_range, min_columns=2)

    def start(self):
        self.imu.start()

    def true_state(self):
        return self.imu.get()[0]

    def log_values(self):
        imu = list(self.imu.log_values()) if self.imu_cols else []
        if self.f is None:
            return ['nan'] * len(ToFEstimator.LOG_COLUMNS) + imu
        return [f'{a.std:.4f}' for a in self.f] + [str(self.used), str(self.rejected), str(self.scan_used),
                                                  str(self.lost[0] + 2 * self.lost[1])] + imu

    def save(self, log_path):
        """<log>_tof.csv: every ToF frame guide-4 used, with the attitude at each step, so a
        flight's odometry can be re-run offline (tools/tof_replay.py)."""
        path = str(log_path)[:-4] + '_tof.csv'
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'roll', 'pitch', 'yaw', 'true_x', 'true_y'] + list(DIRECTIONS))
            for t, r, p, y, tx, ty, zones in self.zone_log:
                w.writerow([f'{t:.4f}', f'{r:.3f}', f'{p:.3f}', f'{y:.3f}', f'{tx:.4f}', f'{ty:.4f}'] +
                           [';'.join(f'{v:.4f}' for v in zones[n]) if n in zones else '' for n in DIRECTIONS])
        return (path,)

    def walls(self):
        return [(p.name, 'xyz'[p.axis], round(p.coord, 3)) for p in self.planes]

    # ------------------------------------------------------------ main entry
    def get(self):
        """(estimated state or None, age in seconds), like GroundTruth.get()."""
        st, age = self.imu.get()
        if st is None:
            return None, age
        with self.lock:
            frames = self.tof.frames()
            new = {n: z for n, (k, z) in frames.items() if k != self.seen.get(n)}
            true = st.get('pos') or (math.nan, math.nan, math.nan)    # Gazebo truth (sim only)
            self.zone_log.append((st['t'], st['roll'], st['pitch'], st['yaw'], true[0], true[1],
                                  {n: frames[n][1] for n in new}))
            if self.cfg.test_gyro_bias_dps:
                if self.bias_t0 is None:
                    self.bias_t0 = st['t']
                st = dict(st)
                st['yaw'] += self.cfg.test_gyro_bias_dps * (st['t'] - self.bias_t0)
            if self.cfg.wall_yaw:
                st = dict(st)
                st['yaw'] += math.degrees(self.yaw_off)
            if self.f is None:
                if len(frames) < len(DIRECTIONS):
                    return None, age                # wait for every sensor once
                self._init(st, frames)
                new = {}
            else:
                self._predict(st)
            if new:
                for n in new:
                    self.seen[n] = frames[n][0]
                self._correct(st, new)
                if self.scan and any(n in HORIZONTAL for n in new):
                    self._scan_step(st, {n: z for n, (_, z) in frames.items() if n in HORIZONTAL})
                self.last_tof_t = st['t']
                if self.cfg.wall_yaw and 'front' in new:
                    self._wall_yaw(st, frames)
            out = dict(st)
            out['pos'] = tuple(a.x[0] for a in self.f)
            out['vel'] = tuple(a.x[1] for a in self.f)
            tof_age = st['t'] - self.last_tof_t
            return out, age + (tof_age if tof_age > 0.2 else 0.0)   # no ToF for 0.2 s -> stale

    # ------------------------------------------------------------ steps
    def _init(self, st, frames):
        c = self.cfg
        self.f = [AxisFilter(0.0, 1e-4, c.sigma_acc_xy, c.sigma_bias),
                  AxisFilter(0.0, 1e-4, c.sigma_acc_xy, c.sigma_bias),
                  AxisFilter(c.rest_z, 1e-4, c.sigma_acc_z, c.sigma_bias)]
        self.t = self.last_tof_t = st['t']
        self.seen = {n: k for n, (k, _) in frames.items()}
        zones = {n: z for n, (_, z) in frames.items()}
        hits = self._hits(st, zones)
        self._learn(hits, st)
        for p in self.planes:
            p.var = 0.0 if p.name == 'floor' else 1e-5    # walls seen at start define the frame
            p.confirmed = True
        # Centre line: if the drone starts in a corridor (two facing side walls < 2 m apart),
        # put y = 0 midway between them. In a wider space (e.g. worlds/loop.sdf, whose start
        # corner sees a wall 3.5 m away) keep the start point as y = 0.
        side = [p for p in self.planes if p.axis == 1]
        left = [p for p in side if p.facing > 0]
        right = [p for p in side if p.facing < 0]
        if left and right and min(p.coord for p in left) - max(p.coord for p in right) < 2.0:
            mid = (min(p.coord for p in left) + max(p.coord for p in right)) / 2
            for p in side:
                p.coord -= mid
            self.f[1].x[0] -= mid
        self._correct(st, zones)

    def _scan_step(self, st, zones):
        """Scan-to-scan odometry: match this frame's horizontal points to the keyframe map
        and correct x / y with the displacement since the keyframe."""
        c, sc = self.cfg, self.scan
        yaw = math.radians(st['yaw'])
        cy, sy = math.cos(yaw), math.sin(yaw)
        lines = []                      # one row of points per sensor, in column order
        for name, z in zones.items():
            body = self.extractor.points({name: z}, st['roll'], st['pitch'])
            if body:
                lines.append([(cy * x - sy * y, sy * x + cy * y) for x, y in body])
        pts = [p for line in lines for p in line]
        fx, fy = self.f[0], self.f[1]
        self.scan_used = 0
        if sc.map is not None:
            res = sc.match(pts, (fx.x[0] - fx.x[3], fy.x[0] - fy.x[3]))
            if res:
                dx, dy, vx, vy = res
                if vx is not None:
                    self.scan_used += fx.update_relative(dx, math.sqrt(vx), c.gate)
                if vy is not None:
                    self.scan_used += fy.update_relative(dy, math.sqrt(vy), c.gate)
        est = (fx.x[0], fy.x[0])
        sc.add_frame(st['t'], est, lines)
        if sc.need_keyframe(st['t'], est):
            sc.make_keyframe(st['t'], est)
            fx.clone()
            fy.clone()

    def _wall_yaw(self, st, frames):
        """Nudge the heading offset towards the heading the straight walls of the current
        horizontal frames give (walls along x / y), resolved near the corrected heading."""
        from .wall_heading import heading, walls, wrap
        zones = {n: z for n, (_, z) in frames.items() if n in HORIZONTAL}
        pts = self.yaw_extractor.points(zones, st['roll'], st['pitch'])
        phis = [phi for phi, _, _ in walls(pts)]
        yaw = math.radians(st['yaw'])
        m = heading(phis, yaw) if phis else None
        if m is not None:
            self.yaw_off += self.cfg.wall_yaw_gain * wrap(m - yaw)
            self.wall_yaw_n += 1

    def _predict(self, st):
        dt = st['t'] - self.t
        self.t = st['t']
        if dt <= 0 or dt > 0.5:
            return
        r, p, y = (math.radians(st[k]) for k in ('roll', 'pitch', 'yaw'))
        fwd, left = G * math.tan(p), -G * math.tan(r)      # ANGLE mode: tilt -> acceleration
        ax = fwd * math.cos(y) - left * math.sin(y)
        ay = fwd * math.sin(y) + left * math.cos(y)
        for f, a in zip(self.f, (ax, ay, 0.0)):
            f.predict(dt, a)

    def _hits(self, st, zones):
        """[(sensor, offset (3), direction d (3), range r, zone index)] for every valid zone
        reading: the hit point relative to the drone is offset + r * d."""
        rays = sensor_rays(st['roll'], st['pitch'], st['yaw'])
        out = []
        for name, ranges in zones.items():
            offset, dirs = rays[name]
            for k, (r, d) in enumerate(zip(ranges, dirs)):
                if math.isfinite(r) and r > 0:
                    out.append((name, offset, d, r, k))
        return out

    def _correct(self, st, zones):
        c = self.cfg
        hits = self._hits(st, zones)
        pos = [a.x[0] for a in self.f]
        n = PARAMS['zones_per_side']
        per_plane = {id(p): [] for p in self.planes}
        free = []
        for h in hits:
            p, rel = self._plane_of(h, pos)
            if p is None:
                free.append(h)
            elif h[2][p.axis] * p.facing > 0.7:
                # Implied drone coordinate, only from rays within ~45 deg of the wall's
                # normal (x walls: front/back sensors, y walls: left/right, z: up/down).
                # Walls are infinite planes here, so a slanting ray that hits a DIFFERENT
                # surface where it crosses a known wall's coordinate (a side ray meeting
                # the tunnel wall just behind the tunnel's entrance face) would claim the
                # drone is at the same place every frame, whatever it really does.
                per_plane[id(p)].append((h[0], h[4] % n, p.coord - rel[p.axis],
                                         pos[1 - p.axis] + rel[1 - p.axis] if p.axis < 2 else 0.0))
        # On or near the ground the down sensor (3 cm below base_link) is closer than its 4 cm
        # minimum range (-inf), or, in Gazebo, sits just below the floor surface and may see
        # nothing at all (+inf). Either way, with no valid down reading: height ~ rest_z.
        down = zones.get('down')
        if down and not any(math.isfinite(r) and r > 0 for r in down) and (
                sum(1 for r in down if r == -math.inf) >= len(down) // 2 or self.f[2].x[0] < 0.12):
            self.f[2].update(c.rest_z + 0.005, 0.01, c.gate, st['t'], c.resync_s)
        self.used = self.rejected = 0
        # Hits from the sensors along each horizontal axis (front/back -> x, left/right -> y)
        facing = [sum(1 for h in hits if h[0] in HORIZONTAL and abs(h[2][a]) > 0.7) for a in (0, 1)]
        for axis in range(3):
            meas = []
            f = self.f[axis]
            for p in list(self.planes):
                if p.axis != axis:
                    continue
                m, lats = self._flat_measurement(per_plane[id(p)], pos[axis], p.name == 'floor')
                if m is None:
                    continue
                if p.confirmed:
                    meas.append((p, m, lats))
                    continue
                # Candidate wall: never used for the position, only tracked. Where it agrees
                # with the estimate, it goes on at least as far as these zones; once it is
                # confirm_len long it is a wall. Disagreeing for drop frames: forget it.
                if abs(m - f.x[0]) <= c.gate * math.sqrt(f.P[0][0] + c.sigma_meas ** 2 + p.var):
                    p.lo, p.hi, p.bad = min(p.lo, min(lats)), max(p.hi, max(lats)), 0
                    if p.hi - p.lo >= c.confirm_len:
                        p.confirmed = True
                else:
                    p.bad += 1
                    if p.bad >= 10:
                        self.planes.remove(p)
            if axis < 2:
                self._track_lost(axis, bool(meas), facing[axis], st['t'])
            accepted, rejected = [], []
            for p, m, lats in meas:
                ok = self.f[axis].update(m, math.sqrt(c.sigma_meas ** 2 + p.var), c.gate, st['t'], c.resync_s)
                self.used += ok
                self.rejected += not ok
                (accepted if ok else rejected).append((p, m))
                if ok and axis < 2 and lats:                # the wall goes on at least this far
                    p.lo, p.hi = min(p.lo, min(lats)), max(p.hi, max(lats))
            # A learned wall that keeps disagreeing while another wall on this axis agrees
            # was not a flat wall (a curved surface learned where it looked flat): forget it,
            # rather than let the filter re-synchronise onto it.
            if axis < 2 and accepted:
                self.lost[axis] = False
            for p, _ in accepted:
                p.bad = 0
            if accepted:
                for p, _ in rejected:
                    p.bad += 1
                    if p.name != 'floor' and 0 < c.drop_after <= p.bad:
                        self.planes.remove(p)
                        self.dropped += 1
            # Refine learned walls (a little SLAM): when two or more walls pinned this axis,
            # each learned wall moves towards where the combined estimate says it is. A wall
            # learned a few cm off (estimate error at that moment, or two surfaces 5 cm apart
            # seen as one) would otherwise bias the estimate for the rest of the flight.
            if len(accepted) >= 2:
                f = self.f[axis]
                for p, m in accepted:
                    if p.var > 0:
                        k = p.var / (p.var + c.sigma_meas ** 2 + f.P[0][0])
                        p.coord -= k * (m - f.x[0])
                        p.var = max(1e-5, p.var * (1 - k))
        if free:
            self._learn(free, st)

    def _flat_measurement(self, vals, predicted, floor=False):
        """One wall's drone-coordinate measurement from this frame's zones on it
        [(sensor, column, implied coordinate, lateral world coordinate)], as
        (measurement or None, lateral coordinates of the zones used). Per sensor, the largest cluster
        of zones agreeing to within flat_tol (ties: nearest the prediction); a flat wall
        gives one tight cluster, a pillar in front of it or a sloped / curved surface
        spreads the values and only the flat part (if any) is kept. For walls the cluster
        must span meas_width (or 3 of 4 columns); the floor (down sensor) need not."""
        tol, n = self.cfg.flat_tol, PARAMS['zones_per_side']
        by_sensor = {}
        for name, col, v, lat in vals:
            by_sensor.setdefault(name, []).append((v, col, lat))
        out = []
        for group in by_sensor.values():
            group.sort()
            best = None
            for i in range(len(group)):
                j = i
                while j + 1 < len(group) and group[j + 1][0] - group[i][0] <= tol:
                    j += 1
                g = group[i:j + 1]
                if len(g) < 2:
                    continue
                if not floor and len({col for _, col, _ in g}) < max(3, (3 * n + 3) // 4):
                    lat = [x for _, _, x in g]
                    if max(lat) - min(lat) < self.cfg.meas_width:
                        continue
                key = (len(g), -abs(statistics.median(v for v, _, _ in g) - predicted))
                if best is None or key > best[0]:
                    best = (key, g)
            if best:
                out.extend(best[1])
        if len(out) < 2:
            return None, []
        return statistics.median(v for v, _, _ in out), [x for _, _, x in out]

    def _track_lost(self, axis, matched, seen, t):
        """An axis whose walls matched no hit for resync_s while its sensors saw something is
        lost (see lost_tol). Rejections are handled by AxisFilter.update (resync_s); this is
        the other way to be lost: too far off for any hit to be matched at all."""
        if matched or not seen:
            self.unmatched_since[axis] = None
            return
        if self.unmatched_since[axis] is None:
            self.unmatched_since[axis] = t
        elif not self.lost[axis] and t - self.unmatched_since[axis] >= self.cfg.resync_s:
            self.lost[axis] = True
            self.lost_count += 1

    def _plane_of(self, hit, pos, learning=False):
        """(known wall this zone hit, or None; hit point relative to the drone). Grazing hits
        count too: a ray 7.5 deg off the corridor axis meets a side wall 3.8 m away, and
        that hit must not be mistaken for a new wall ahead. learning=True uses a much wider
        tolerance (learn_margin): a hit that MIGHT be on a known wall, given a few degrees
        of attitude error, is not evidence of a new one. Learning a wall from side-wall
        hits is the worst failure: those hits move with the drone, so the phantom wall
        says "you are not moving" while the drone flies off."""
        _, off, d, r, _ = hit
        rel = [off[i] + r * d[i] for i in range(3)]
        best = None
        for p in self.planes:
            lost = p.axis < 2 and self.lost[p.axis] and not learning
            if p.axis < 2:
                lat = pos[1 - p.axis] + rel[1 - p.axis]
                margin = self.cfg.lost_tol if lost else self.cfg.extent_margin
                if not p.lo - margin <= lat <= p.hi + margin:
                    continue                    # beyond the stretch of this wall seen so far
            err = abs(pos[p.axis] + rel[p.axis] - p.coord)
            # As tight as the uncertainty allows: walls are infinite planes here, so a hit on
            # the end wall near a corner is also close to the side wall's plane.
            if learning:
                tol = 0.05 + 3 * self.f[p.axis].std + self.cfg.learn_margin * r
            else:
                cap = self.cfg.lost_tol if lost else self.cfg.plane_tol
                tol = min(cap, 0.03 + 3 * self.f[p.axis].std + 0.01 * r)
            if d[p.axis] * p.facing > 0.02 and err < tol and (best is None or err < best[0]):
                best = (err, p)
        return (best[1] if best else None), rel

    def _learn(self, hits, st):
        """New walls from hits that belong to no known wall: per sensor, along the axis it
        points (front/back -> x, left/right -> y, up -> z), if enough zones agree."""
        c = self.cfg
        pos = [a.x[0] for a in self.f]
        by_sensor = {}
        n = PARAMS['zones_per_side']
        for h in hits:
            if h[0] != 'down':                                     # the floor is known
                by_sensor.setdefault(h[0], []).append(h)
        # Nearest walls first, and drop hits that a wall found meanwhile explains: a
        # centred drone's front sensor sees the left wall in one column and the right
        # wall in another, both at the same x, which looks like a wall ahead.
        unexplained = lambda name: [h for h in by_sensor[name] if self._plane_of(h, pos, True)[0] is None]  # noqa: E731
        order = sorted((name for name in by_sensor if unexplained(name)),
                       key=lambda name: statistics.median(h[3] for h in unexplained(name)))
        for name in order:
            rays = [h[1:] for h in unexplained(name)]
            if not rays:
                continue
            mean = [sum(d[i] for _, d, _, _ in rays) / len(rays) for i in range(3)]
            axis = max(range(3), key=lambda i: abs(mean[i]))
            facing = 1 if mean[axis] > 0 else -1
            lateral = {k: off[1 - axis] + r * d[1 - axis] for off, d, r, k in rays} if axis < 2 else {}
            rng = {k: r for _, _, r, k in rays}

            def wide(group):
                cols = {k % n for _, k in group}
                if len(cols) >= max(3, (3 * n + 3) // 4):
                    return True
                if axis == 2:
                    return False
                # Far and narrow: a flat wall seen by two columns is also seen by every column
                # between them. A gap means two different surfaces that only happen to line
                # up: grazing hits far down a side wall and on the side of a cabinet, both at
                # x = 6.0 through a doorway (flight 20261207_104724: wall learned 0.5 m short).
                if max(cols) - min(cols) + 1 != len(cols):
                    return False
                lat = [lateral[k] for _, k in group]
                return max(lat) - min(lat) >= c.learn_width and min(rng[k] for _, k in group) >= c.learn_far
            pts = sorted((pos[axis] + off[axis] + r * d[axis], k) for off, d, r, k in rays
                         if d[axis] * facing > 0.7)
            # The largest cluster of zones agreeing to within learn_spread, spanning at least
            # 2 zone rows AND 2 columns. The hits of one column all lie on one vertical
            # line (same horizontal direction), and ANY vertical wall through that line
            # fits them, whichever way it faces: a second column fixes the orientation.
            best = None
            for i in range(len(pts)):
                j = i
                while j + 1 < len(pts) and pts[j + 1][0] - pts[i][0] <= c.learn_spread:
                    j += 1
                group = pts[i:j + 1]
                if (len(group) >= c.min_zones and len({k // n for _, k in group}) >= 2
                        and len({k % n for _, k in group}) >= 2 and wide(group)
                        and (best is None or len(group) > len(best))):
                    best = group
            if best is None:
                continue
            coord = statistics.median(v for v, _ in best)
            lo, hi = -math.inf, math.inf
            if axis < 2:
                lats = [pos[1 - axis] + lateral[k] for _, k in best]
                lo, hi = min(lats), max(lats)
            same = [p for p in self.planes if p.axis == axis and p.facing == facing]
            near = [p for p in same if abs(p.coord - coord) < c.merge_tol]
            if near:                                               # a new stretch of a known wall
                p = min(near, key=lambda p: abs(p.coord - coord))
                p.lo, p.hi = min(p.lo, lo), max(p.hi, hi)
                continue
            m = c.extent_margin
            if any(abs(p.coord - coord) < 0.5 and p.lo - m <= hi and lo <= p.hi + m for p in same):
                continue                                           # nearly known, right here
            var = self.f[axis].P[0][0] + (c.learn_spread / 2) ** 2
            self.planes.append(Plane(axis, coord, facing, f'{name}@{"xyz"[axis]}={coord:+.2f}', var,
                                     confirmed=axis == 2 or hi - lo >= c.confirm_len, lo=lo, hi=hi))
