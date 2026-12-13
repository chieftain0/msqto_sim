"""Graph SLAM as a state source for Flight (fly.py --estimator graphslam).

Odometry = the ToF + IMU wall estimator of guide 4 (msqto_sim/tof_estimate.py): the
only sensors are the six ToF and the IMU, no optical flow. On top of it, graph SLAM for
sparse sensing (msqto_sim/sparse_gslam, guides 7 and 8) builds wall lines and submaps
from the four horizontal sensors and corrects the drift:

    corrected pose = T  o  odometry pose

where T (a 2D shift + rotation) is updated whenever SLAM has processed a new frame. The
controller flies on the corrected position; height and attitude come straight from the
odometry source (height from the down sensor).

SLAM runs in a background thread so that a slow step (a loop-closure search can take a
few hundred milliseconds in Python) never delays the 50 Hz control loop: get() only
queues frames and applies the latest T. Set SYNC = True (tools/dry_run.py does) to run
it inline instead, which keeps the faster-than-real-time dry run deterministic.

For tests the odometry fed to SLAM (and flown on) can be made worse on purpose
(GraphSlamSourceConfig odom_scale / gyro_bias_dps), e.g. to see what an uncorrected IMU
yaw drift would do: Gazebo's attitude is perfect, a real gyro's is not.
"""
import csv
import math
import queue
import threading
from dataclasses import dataclass

from .nanoslam import FrameExtractor, se2
from .sparse_gslam import GraphSlamConfig, SparseGraphSLAM
from .tof import DIRECTIONS

SYNC = False


@dataclass
class GraphSlamSourceConfig:
    slam_rate_hz: float = 7.5       # frames per second fed to SLAM (as in the offline tests)
    slam_max_range: float = 1.5     # m, horizontal points further away are not used
    odom_scale: float = 0.0         # test only: odometry distance error (0.05 = reads 5 % long)
    gyro_bias_dps: float = 0.0      # test only: yaw drift added to the odometry (deg/s)


class GraphSlamSource:
    LOG_COLUMNS = ['odom_x', 'odom_y', 'odom_yaw', 'slam_kf', 'slam_lines', 'slam_loops', 'slam_lag']

    def __init__(self, odom_source, tof, cfg=None, slam_cfg=None):
        self.odom, self.tof = odom_source, tof
        self.cfg = cfg or GraphSlamSourceConfig()
        self.slam = SparseGraphSLAM(slam_cfg or GraphSlamConfig())
        self.extractor = FrameExtractor(max_range=self.cfg.slam_max_range)
        self.lock = threading.Lock()
        self.T = (0.0, 0.0, 0.0)            # odometry frame -> SLAM frame
        self.last_feed_t = None
        self.raw_prev = None                # undegraded odometry pose at the previous step
        self.odom_pose = None               # (degraded) odometry pose, radians
        self.prev_t = None
        self.frames_fed = 0
        self.frames_done = 0
        self.frame_log = []                 # (t, odometry pose, body-frame points) per frame fed
        self.q = queue.Queue()
        self.worker = None
        self.extra = list(getattr(odom_source, 'LOG_COLUMNS', []))     # the odometry's own columns
        self.LOG_COLUMNS = self.extra + GraphSlamSource.LOG_COLUMNS

    # ---------------------------------------------------------------- source API
    def start(self):
        self.odom.start()
        if not SYNC:
            self.worker = threading.Thread(target=self._run, daemon=True)
            self.worker.start()

    def true_state(self):
        return self.odom.true_state()

    def log_values(self):
        vals = list(self.odom.log_values()) if self.extra else []
        p = self.odom_pose or (math.nan, math.nan, math.nan)
        # no lock: these only grow, and the control loop must never wait for SLAM
        kf, lines, loops = len(self.slam.lm.poses), len(self.slam.lm.lms), len(self.slam.loops)
        return vals + [f'{p[0]:.4f}', f'{p[1]:.4f}', f'{math.degrees(p[2]):.2f}', str(kf), str(lines),
                       str(loops), str(self.frames_fed - self.frames_done)]

    def get(self):
        st, age = self.odom.get()
        if st is None:
            return None, age
        self._advance_odometry(st)
        t = st['t']
        if self.last_feed_t is None or t - self.last_feed_t >= 1.0 / self.cfg.slam_rate_hz - 1e-6:
            self.last_feed_t = t
            self._feed(st)
        with self.lock:
            T = self.T
        x, y, yaw = se2.compose(T, self.odom_pose)
        c, s = math.cos(T[2]), math.sin(T[2])
        vx, vy = self._odom_vel(st)
        out = dict(st)
        out['pos'] = (x, y, st['pos'][2])
        out['vel'] = (c * vx - s * vy, s * vx + c * vy, st['vel'][2])
        out['yaw'] = math.degrees(yaw)
        return out, age

    # ---------------------------------------------------------------- odometry
    def _advance_odometry(self, st):
        raw = (st['pos'][0], st['pos'][1], math.radians(st['yaw']))
        if self.raw_prev is None:
            self.odom_pose, self.prev_t = raw, st['t']
        else:
            d = se2.between(self.raw_prev, raw)
            dt = max(0.0, st['t'] - self.prev_t)
            k = 1.0 + self.cfg.odom_scale
            d = (k * d[0], k * d[1], d[2] + math.radians(self.cfg.gyro_bias_dps) * dt)
            self.odom_pose = se2.compose(self.odom_pose, d)
            self.prev_t = st['t']
        self.raw_prev = raw

    def _odom_vel(self, st):
        """Odometry-frame velocity (rotated like the degraded odometry)."""
        raw_yaw = math.radians(st['yaw'])
        rot = self.odom_pose[2] - raw_yaw
        c, s = math.cos(rot), math.sin(rot)
        k = 1.0 + self.cfg.odom_scale
        vx, vy = k * st['vel'][0], k * st['vel'][1]
        return c * vx - s * vy, s * vx + c * vy

    # ---------------------------------------------------------------- SLAM
    def _feed(self, st):
        frames = self.tof.frames()
        zones = {n: z for n, (_, z) in frames.items() if n in DIRECTIONS}
        if not zones:
            return
        pts = self.extractor.points(zones, st['roll'], st['pitch'])
        # every SLAM input, for re-running other SLAM back-ends offline on the same data
        # (<log>_frames.csv, tools/gslam_original.py)
        self.frame_log.append((st['t'], self.odom_pose, pts))
        self.frames_fed += 1
        item = (self.odom_pose, pts)
        if SYNC:
            self._process(*item)
        else:
            self.q.put(item)

    def _run(self):
        while True:
            self._process(*self.q.get())

    def _process(self, odom_pose, pts):
        # Only this thread touches self.slam while flying; the lock only guards T.
        self.slam.update(odom_pose, pts)
        T = se2.compose(self.slam.pose(), se2.inverse(odom_pose))
        with self.lock:
            self.T = T
        self.frames_done += 1

    # ---------------------------------------------------------------- after the flight
    def save(self, log_path):
        """<log>_slam.csv: every SLAM frame's odometry and final corrected pose, and
        <log>_slam_map.csv: the map points (corrected), for tools/plot_slam.py."""
        import time
        end = time.monotonic() + 30.0                # let the worker finish queued frames
        while self.frames_done < self.frames_fed and time.monotonic() < end:
            time.sleep(0.05)
        traj = self.slam.trajectory()
        frames = self.slam.frames
        loops = [(lp['cur'], lp['ref']) for lp in self.slam.loops]
        stem = str(log_path)[:-4]
        with open(stem + '_slam.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['frame', 'x', 'y', 'yaw', 'loop_to'])
            loop_of = dict(loops)
            for i, p in enumerate(traj):
                w.writerow([i, f'{p[0]:.4f}', f'{p[1]:.4f}', f'{math.degrees(p[2]):.2f}', loop_of.get(i, '')])
        with open(stem + '_slam_map.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['x', 'y'])
            for p, pts in zip(traj, frames):
                for q in pts:
                    g = se2.apply(p, q)
                    w.writerow([f'{g[0]:.3f}', f'{g[1]:.3f}'])
        with open(stem + '_frames.csv', 'w', newline='') as f:
            # SLAM input: time, odometry pose, and the frame's points in the drone's body
            # frame (x forward, y left; "x:y" pairs separated by ";")
            w = csv.writer(f)
            w.writerow(['t', 'odom_x', 'odom_y', 'odom_yaw', 'points'])
            for t, (ox, oy, oyaw), pts in self.frame_log:
                w.writerow([f'{t:.4f}', f'{ox:.4f}', f'{oy:.4f}', f'{oyaw:.5f}',
                            ';'.join(f'{x:.4f}:{y:.4f}' for x, y in pts)])
        out = (stem + '_slam.csv', stem + '_slam_map.csv', stem + '_frames.csv')
        return out + tuple(self.odom.save(log_path)) if hasattr(self.odom, 'save') else out
