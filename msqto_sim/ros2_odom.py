"""The simplified flow's odometry: guide 4 -> robot_localization's odom EKF -> sparse-gslam.
fly.py waypoints ... --estimator graphslam-original --attitude betaflight --position odom-ekf

  Betaflight attitude (MSP) -> guide 4 (ToF; walls fix its yaw)
     -- pose x, y, yaw (kind 3) + body velocity vx, vy (kind 0), every control step --> ZeroMQ 5612
        -> ros2_localization (run.sh odom): ONE EKF, odom -> base_link (config/ekf_odom.yaml)
     <- ZeroMQ 5611 '<7d': t, x, y, yaw, vx, vy, yaw rate (odometry/filtered)
  this source's state = guide 4's, with x, y, yaw and vx, vy replaced by the EKF's (z, vz,
  roll, pitch stay guide 4's) -> OriginalGraphSlamSource (map -> odom) -> fly.py

So the original sparse-gslam is fed the EKF's odometry (step C of docs/3_localization_and_slam.md)
and fly.py flies on map -> odom -> base_link: T (SLAM) composed with this odometry.
If the EKF's output stops coming (> stale_s old) this source passes guide 4 through
(counted in ekf_fallback), so the flight goes on without ROS 2.
"""
import math
import struct
import threading


class OdomEkfLink:
    """ZeroMQ to the bridge in mode odom: send guide 4's pose / velocity, receive the EKF's odometry."""

    def __init__(self, host='localhost'):
        self.host = host
        self.lock = threading.Lock()
        self.odom = None                # (t, x, y, yaw rad, vx, vy body, yaw rate)
        self.push = None

    def start(self):
        import zmq
        ctx = zmq.Context.instance()
        self.push = ctx.socket(zmq.PUSH)
        self.push.setsockopt(zmq.LINGER, 0)
        self.push.setsockopt(zmq.SNDHWM, 200)
        self.push.connect(f'tcp://{self.host}:5612')
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.SUBSCRIBE, b'')
        self.sub.setsockopt(zmq.RCVTIMEO, 200)
        self.sub.connect(f'tcp://{self.host}:5611')
        self._zmq = zmq
        threading.Thread(target=self._receive, daemon=True).start()

    def send(self, kind, t, a, b, c=0.0):
        try:
            self.push.send(struct.pack('<5d', kind, t, a, b, c), self._zmq.NOBLOCK)
        except self._zmq.Again:
            pass

    def _receive(self):
        while True:
            try:
                data = self.sub.recv()
            except self._zmq.Again:
                continue
            if len(data) == 56:
                v = struct.unpack('<7d', data)
                with self.lock:
                    self.odom = v


class Ros2OdomSource:
    LOG_COLUMNS = ['g4_x', 'g4_y', 'g4_yaw', 'ekf_x', 'ekf_y', 'ekf_yaw', 'ekf_age', 'ekf_fallback']

    def __init__(self, guide4, link=None, stale_s=0.5):
        self.g4, self.stale_s = guide4, stale_s
        self.link = link or OdomEkfLink()
        self.extra = list(getattr(guide4, 'LOG_COLUMNS', []))
        self.LOG_COLUMNS = self.extra + Ros2OdomSource.LOG_COLUMNS
        self.fallbacks = 0
        self.last = None                # (guide-4 state, EKF tuple or None)

    def start(self):
        self.g4.start()
        self.link.start()

    def true_state(self):
        return self.g4.true_state()

    def save(self, log_path):
        return self.g4.save(log_path)

    def walls(self):
        return self.g4.walls()

    def get(self):
        st, age = self.g4.get()
        if st is None:
            return None, age
        t, yaw = st['t'], math.radians(st['yaw'])
        c, s = math.cos(yaw), math.sin(yaw)
        vx, vy = st['vel'][0], st['vel'][1]
        self.link.send(0, t, c * vx + s * vy, -s * vx + c * vy)          # world -> body
        self.link.send(3, t, st['pos'][0], st['pos'][1], yaw)
        with self.link.lock:
            o = self.link.odom
        if o is None or t - o[0] > self.stale_s:
            self.fallbacks += 1
            self.last = (st, None)
            return st, age
        _, x, y, oyaw, bvx, bvy, _ = o
        c, s = math.cos(oyaw), math.sin(oyaw)
        out = dict(st)
        out['pos'] = (x, y, st['pos'][2])
        out['vel'] = (c * bvx - s * bvy, s * bvx + c * bvy, st['vel'][2])
        out['yaw'] = math.degrees(oyaw)
        self.last = (st, o)
        return out, age

    def log_values(self):
        vals = list(self.g4.log_values()) if self.extra else []
        if self.last is None:
            return vals + ['nan'] * 7 + [str(self.fallbacks)]
        g, o = self.last
        vals += [f'{g["pos"][0]:.4f}', f'{g["pos"][1]:.4f}', f'{g["yaw"]:.2f}']
        if o is None:
            return vals + ['nan'] * 4 + [str(self.fallbacks)]
        return vals + [f'{o[1]:.4f}', f'{o[2]:.4f}', f'{math.degrees(o[3]):.2f}',
                       f'{max(0.0, g["t"] - o[0]):.3f}', str(self.fallbacks)]
