"""Attitude from the standard ROS 2 pipeline instead of Gazebo's perfect attitude:
fly.py ... --attitude ros2   (step A of replacing our own odometry with ROS packages).

  Gazebo IMU sensor (/msqto/imu, 200 Hz, noisy, biased; models/msqto/model.sdf)
    -> ZeroMQ tcp://localhost:5610 -> ros2_localization container (ros2_localization/run.sh):
       imu_filter_madgwick (roll, pitch, yaw by gyro integration) -> robot_localization EKF
    <- ZeroMQ tcp://localhost:5611: roll, pitch, yaw, yaw rate (+ EKF x, y, vx, vy for step B)

Used as the `imu` of ToFEstimator (which only takes t, roll, pitch, yaw from it): get()
returns Gazebo's state with roll / pitch / yaw replaced by the ROS 2 estimate. Time stays
the simulation's. Logged per sample: the estimate, the truth, and how old the estimate is.
Without a magnetometer the yaw drifts with the gyro's bias (~0.1 deg/s here): correcting
it is graph SLAM's job (map -> odom).
"""
import math
import struct
import threading
import time

from .bf_link import GroundTruth


class Ros2Attitude:
    LOG_COLUMNS = ['att_roll', 'att_pitch', 'att_yaw', 'true_roll', 'true_pitch', 'true_yaw', 'att_age']

    def __init__(self, host='localhost', wait_s=15.0):
        self.truth = GroundTruth()
        self.host, self.wait_s = host, wait_s
        self.lock = threading.Lock()
        self.att = None                 # (t, roll, pitch, yaw, yaw rate, x, y, vx, vy), rad
        self.last = None                # last (estimate, truth) for the log
        self.imu_sent = 0
        self.fused = None               # map EKF (step B): (t, x, y, yaw rad, vx, vy body)
        self.push_b = None

    def start(self):
        import zmq
        from gz.msgs.imu_pb2 import IMU
        from gz.transport import Node
        self.truth.start()
        ctx = zmq.Context.instance()
        self.push = ctx.socket(zmq.PUSH)
        self.push.setsockopt(zmq.LINGER, 0)
        self.push.setsockopt(zmq.SNDHWM, 400)
        self.push.connect(f'tcp://{self.host}:5610')
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.SUBSCRIBE, b'')
        self.sub.setsockopt(zmq.RCVTIMEO, 200)
        self.sub.connect(f'tcp://{self.host}:5611')
        self._zmq = zmq
        threading.Thread(target=self._receive, daemon=True).start()
        self.node = Node()              # keep a reference or the subscription stops
        if not self.node.subscribe(IMU, '/msqto/imu', self._on_imu):
            raise RuntimeError('cannot subscribe to /msqto/imu')
        end = time.monotonic() + self.wait_s
        while self.att is None and time.monotonic() < end:
            time.sleep(0.05)
        if self.att is None:
            raise RuntimeError(f'no attitude from ROS 2 after {self.wait_s:.0f} s ({self.imu_sent} IMU '
                               'samples sent): is ros2_localization/run.sh running? Does the world load '
                               'gz-sim-imu-system?')
        print(f'[info] attitude from ROS 2 (imu_filter_madgwick + robot_localization), {self.imu_sent} IMU samples so far')

    def _on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        w, a = msg.angular_velocity, msg.linear_acceleration
        try:
            self.push.send(struct.pack('<7d', t, w.x, w.y, w.z, a.x, a.y, a.z), self._zmq.NOBLOCK)
            self.imu_sent += 1
        except self._zmq.Again:
            pass

    def _receive(self):
        while True:
            try:
                data = self.sub.recv()
            except self._zmq.Again:
                continue
            if len(data) == 72:
                v = struct.unpack('<9d', data)
                with self.lock:
                    self.att = v
            elif len(data) == 48:
                v = struct.unpack('<6d', data)
                with self.lock:
                    self.fused = v

    # ---------------------------------------------------------------- step B (Ros2FusedSource)
    def send_b(self, kind, t, a, b, c=0.0):
        """kind 0: body velocity (vx, vy); kind 1: SLAM pose (x, y, yaw rad) of the frame at t."""
        if self.push_b is None:
            self.push_b = self._zmq.Context.instance().socket(self._zmq.PUSH)
            self.push_b.setsockopt(self._zmq.LINGER, 0)
            self.push_b.setsockopt(self._zmq.SNDHWM, 200)
            self.push_b.connect(f'tcp://{self.host}:5612')
        try:
            self.push_b.send(struct.pack('<5d', kind, t, a, b, c), self._zmq.NOBLOCK)
        except self._zmq.Again:
            pass

    def get(self):
        st, age = self.truth.get()
        if st is None:
            return None, age
        with self.lock:
            att = self.att
        out = dict(st)
        if att is not None:
            out['roll'], out['pitch'], out['yaw'] = (math.degrees(a) for a in att[1:4])
            out['att_age'] = max(0.0, st['t'] - att[0])
        self.last = (out, st)
        return out, age

    def log_values(self):
        if self.last is None:
            return ['nan'] * len(self.LOG_COLUMNS)
        est, tru = self.last
        return [f'{est[k]:.3f}' for k in ('roll', 'pitch', 'yaw')] + \
               [f'{tru[k]:.3f}' for k in ('roll', 'pitch', 'yaw')] + [f'{est.get("att_age", math.nan):.3f}']
