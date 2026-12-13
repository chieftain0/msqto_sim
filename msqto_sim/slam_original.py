"""The ORIGINAL sparse-gslam (C++, unchanged, in Docker) as a live state source for Flight:
fly.py --estimator graphslam-original.

Odometry = guide 4 (msqto_sim/tof_estimate.py). 7.5 times a second the four horizontal
sensors' middle zone rows become a few body-frame points (msqto_sim/frames.py), and that
frame goes, with the odometry pose, to the original running in the container
(sparse_gslam_ros/run_live.sh, adapter msqto_live/live_runner.cpp), over ZeroMQ:

    frame  -> tcp://localhost:5600   t, odometry x y yaw, 24 ranges (the ring of
                                     sparse_gslam_ros/config/slam.yaml; 99 = no return)
    pose   <- tcp://localhost:5601   t, the original's corrected x y yaw for that frame, then
                                     its keyframes, accepted loop closures and last optimised
                                     keyframe index (logged: slam_kf, slam_loops, slam_opt)

As before, the controller flies on   corrected pose = T o odometry,  with
T = original's pose(t) o odometry(t)^-1   updated whenever a corrected pose comes back.
The original only answers once its first multiscan is full (15 frames, 2 s): until then T is
the identity (odometry alone).

For tests the odometry fed to SLAM (and flown on) can be made worse on purpose
(GraphSlamSourceConfig odom_scale / gyro_bias_dps: fly.py --odom-scale, --gyro-bias-dps),
e.g. to see what a real gyro's yaw drift would do: Gazebo's attitude is perfect.
(Until December 2026 our own Python port of sparse-gslam ran here instead, --estimator
graphslam: archive/python_slam_ports.)
"""
import csv
import math
import struct
import threading

from dataclasses import dataclass

from . import se2
from .frames import FrameExtractor

RING_N, RING_MIN, RING_STEP, EMPTY = 24, -172.5, 15.0, 99.0


def ring24(pts):
    """Body-frame points -> 24 ranges, one per zone column direction (-172.5 + 15 k deg)."""
    out = [EMPTY] * RING_N
    for x, y in pts:
        k = round((math.degrees(math.atan2(y, x)) - RING_MIN) / RING_STEP) % RING_N
        out[k] = min(out[k], math.hypot(x, y))
    return out


@dataclass
class GraphSlamSourceConfig:
    slam_rate_hz: float = 7.5       # frames per second fed to SLAM
    slam_max_range: float = 1.5     # m, horizontal points further away are not used
    odom_scale: float = 0.0         # test only: odometry distance error (0.05 = reads 5 % long)
    gyro_bias_dps: float = 0.0      # test only: yaw drift added to the odometry (deg/s), after guide 4.
                                    # fly.py --gyro-bias-dps puts it in guide 4's IMU heading instead
                                    # (ToFEstimatorConfig.test_gyro_bias_dps), as a real gyro's


class OriginalGraphSlamSource:
    # slam_lines is always 0 (the original does not report it); kept so old logs and tools line up
    LOG_COLUMNS = ['odom_x', 'odom_y', 'odom_yaw', 'slam_kf', 'slam_lines', 'slam_loops', 'slam_lag', 'slam_opt']

    def __init__(self, odom_source, tof, cfg=None, host='localhost'):
        self.odom, self.tof = odom_source, tof
        self.cfg = cfg or GraphSlamSourceConfig()
        self.extractor = FrameExtractor(max_range=self.cfg.slam_max_range)
        self.lock = threading.Lock()
        self.T = (0.0, 0.0, 0.0)     # odometry frame -> SLAM frame
        self.last_feed_t = None
        self.raw_prev = None         # undegraded odometry pose at the previous step
        self.odom_pose = None        # (degraded) odometry pose, radians
        self.prev_t = None
        self.frames_fed = 0          # frames actually sent
        self.frames_done = 0         # frames the original has answered (or skipped)
        self.frame_log = []          # (t, odometry pose, body-frame points) per frame: <log>_frames.csv
        self.extra = list(getattr(odom_source, 'LOG_COLUMNS', []))     # the odometry's own columns
        self.LOG_COLUMNS = self.extra + OriginalGraphSlamSource.LOG_COLUMNS
        self.host = host
        self.sent = {}               # frame time -> odometry pose it was sent with
        self.answers = []            # (t, x, y, yaw rad) corrected poses received
        self.running = True
        self.frames_tried = 0        # frames we tried to send (frames_fed: actually sent)
        self.stats = (0, 0, 0)       # the original's keyframes, loop closures, last optimised keyframe

    # ---------------------------------------------------------------- source API
    def start(self):
        import zmq                   # python3-zmq (apt) / pyzmq
        self.odom.start()
        ctx = zmq.Context.instance()
        self.push = ctx.socket(zmq.PUSH)
        self.push.setsockopt(zmq.LINGER, 0)
        self.push.setsockopt(zmq.SNDHWM, 50)
        self.push.connect(f'tcp://{self.host}:5600')
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.SUBSCRIBE, b'')
        self.sub.setsockopt(zmq.RCVTIMEO, 200)
        self.sub.connect(f'tcp://{self.host}:5601')
        self._zmq = zmq
        self.worker = threading.Thread(target=self._receive, daemon=True)
        self.worker.start()

    def true_state(self):
        return self.odom.true_state()

    def log_values(self):
        vals = list(self.odom.log_values()) if self.extra else []
        p = self.odom_pose or (math.nan, math.nan, math.nan)
        kf, loops, opt = self.stats
        return vals + [f'{p[0]:.4f}', f'{p[1]:.4f}', f'{math.degrees(p[2]):.2f}', str(kf),
                       '0', str(loops), str(self.frames_fed - self.frames_done), str(opt)]

    def get(self):
        """Corrected state: position and yaw = T o odometry, velocity rotated by T."""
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
        """Integrate guide 4's motion step by step, with the test degradation applied."""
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
        """Odometry-frame velocity (scaled and rotated like the degraded odometry)."""
        raw_yaw = math.radians(st['yaw'])
        rot = self.odom_pose[2] - raw_yaw
        c, s = math.cos(rot), math.sin(rot)
        k = 1.0 + self.cfg.odom_scale
        vx, vy = k * st['vel'][0], k * st['vel'][1]
        return c * vx - s * vy, s * vx + c * vy

    # ---------------------------------------------------------------- frames out
    def _feed(self, st):
        frames = self.tof.frames()
        zones = {n: z for n, (_, z) in frames.items()}
        if not zones:
            return
        pts = self.extractor.points(zones, st['roll'], st['pitch'])
        self.frame_log.append((st['t'], self.odom_pose, pts))
        t, (x, y, yaw) = st['t'], self.odom_pose
        msg = struct.pack('<4d', t, x, y, yaw) + struct.pack(f'<{RING_N}f', *ring24(pts))
        with self.lock:
            self.sent[t] = (x, y, yaw)
        self.frames_tried += 1
        try:
            self.push.send(msg, self._zmq.NOBLOCK)
            self.frames_fed += 1
        except self._zmq.Again:
            pass                     # container not running / not keeping up: fly on as before
        if self.frames_tried == 75 and not self.answers:
            print('[warn] no corrected pose from the original sparse-gslam after 10 s: '
                  'is sparse_gslam_ros/run_live.sh running? Flying on odometry.')

    # ---------------------------------------------------------------- poses in
    def _receive(self):
        while self.running:
            try:
                data = self.sub.recv()
            except self._zmq.Again:
                continue
            if len(data) == 56:          # with the original's keyframe / loop-closure counts
                t, x, y, yaw, kf, loops, opt = struct.unpack('<7d', data)
                self.stats = (int(kf), int(loops), int(opt))
            elif len(data) == 32:        # adapter built before those were added
                t, x, y, yaw = struct.unpack('<4d', data)
            else:
                continue
            with self.lock:
                odom = self.sent.pop(t, None)
                for old in [k for k in self.sent if k < t]:     # answered or skipped
                    del self.sent[old]
                if odom is None:
                    continue
                self.T = se2.compose((x, y, yaw), se2.inverse(odom))
                self.answers.append((t, x, y, yaw, self.stats))
                self.frames_done = self.frames_fed - len(self.sent)

    # ---------------------------------------------------------------- after the flight
    def save(self, log_path):
        """<log>_slam_orig.csv: the original's corrected pose per frame, and <log>_frames.csv
        (the frames sent, for re-running offline: tools/gslam_original.py)."""
        self.running = False
        stem = str(log_path)[:-4]
        with open(stem + '_slam_orig.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'keyframes', 'loops', 'opt_index'])
            for t, x, y, yaw, (kf, loops, opt) in self.answers:
                w.writerow([f'{t:.4f}', f'{x:.4f}', f'{y:.4f}', f'{math.degrees(yaw):.2f}', kf, loops, opt])
        with open(stem + '_frames.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'odom_x', 'odom_y', 'odom_yaw', 'points'])
            for t, (ox, oy, oyaw), pts in self.frame_log:
                w.writerow([f'{t:.4f}', f'{ox:.4f}', f'{oy:.4f}', f'{oyaw:.5f}',
                            ';'.join(f'{x:.4f}:{y:.4f}' for x, y in pts)])
        out = (stem + '_slam_orig.csv', stem + '_frames.csv')
        return out + tuple(self.odom.save(log_path)) if hasattr(self.odom, 'save') else out
