"""Ros2FusedSource (step B) with stand-ins for the SLAM source and the ROS 2 link: what it
sends to the bridge, and what it flies on."""
import math
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from msqto_sim.ros2_fused import Ros2FusedSource  # noqa: E402


class FakeSlam:
    LOG_COLUMNS = ['odom_x']

    def __init__(self):
        self.answers, self.frames_tried, self.frame_log = [], 0, []
        self.st = {'t': 10.0, 'pos': (1.0, 2.0, 0.5), 'vel': (0.0, 0.3, 0.0), 'yaw': 90.0,
                   'roll': 0.0, 'pitch': 0.0}

    def get(self):
        return dict(self.st), 0.0

    def log_values(self):
        return ['1.0']


class FakeRos2:
    def __init__(self):
        self.lock, self.fused, self.sent = threading.Lock(), None, []

    def send_b(self, kind, t, a, b, c=0.0):
        self.sent.append((kind, t, a, b, c))


class TestRos2Fused(unittest.TestCase):
    def test_startup_anchor_velocity_and_fallback(self):
        slam, ros2 = FakeSlam(), FakeRos2()
        src = Ros2FusedSource(slam, ros2)
        slam.frames_tried = 1
        st, _ = src.get()
        assert st['pos'] == (1.0, 2.0, 0.5)                     # no EKF output yet: flies on SLAM
        kind, t, vx, vy, _ = ros2.sent[0]
        assert kind == 0 and abs(vx - 0.3) < 1e-9 and abs(vy) < 1e-9   # world +y at yaw 90 = body +x
        assert ros2.sent[1][0] == 1 and ros2.sent[1][2:4] == (1.0, 2.0)  # start-up anchor
        assert src.fallbacks == 1
        assert len(src.log_values()) == len(src.LOG_COLUMNS)

    def test_forwards_answers_and_flies_on_ekf(self):
        slam, ros2 = FakeSlam(), FakeRos2()
        src = Ros2FusedSource(slam, ros2)
        slam.answers = [(9.8, 1.1, 2.1, 0.1), (9.9, 1.2, 2.2, 0.2)]
        ros2.fused = (9.95, 3.0, 4.0, math.pi / 2, 0.5, 0.0)
        st, _ = src.get()
        assert [m[0] for m in ros2.sent] == [0, 1, 1]
        assert st['pos'] == (3.0, 4.0, 0.5) and abs(st['yaw'] - 90.0) < 1e-9
        assert abs(st['vel'][0]) < 1e-9 and abs(st['vel'][1] - 0.5) < 1e-9
        src.get()
        assert [m[0] for m in ros2.sent] == [0, 1, 1, 0]        # each answer only once
        assert len(src.log_values()) == len(src.LOG_COLUMNS)
        ros2.fused = (9.0, 3.0, 4.0, 0.0, 0.0, 0.0)               # 1 s old: stale
        st, _ = src.get()
        assert st['pos'] == (1.0, 2.0, 0.5) and src.fallbacks == 1

    def test_wall_heading_sent_near_ekf_yaw(self):
        slam, ros2 = FakeSlam(), FakeRos2()
        src = Ros2FusedSource(slam, ros2, wall_heading=True)
        ros2.fused = (9.95, 3.0, 4.0, 0.05, 0.0, 0.0)            # EKF yaw ~2.9 deg
        slam.frame_log.append((9.9, (0, 0, 0), [(0.8, -0.3), (0.8, -0.1), (0.8, 0.1), (0.8, 0.3)]))
        src.get()
        walls_sent = [m for m in ros2.sent if m[0] == 2]
        self.assertEqual(len(walls_sent), 1)
        self.assertAlmostEqual(walls_sent[0][2], 0.0, places=6)  # wall along body y -> heading 0
        self.assertEqual(len(src.log_values()), len(src.LOG_COLUMNS))


if __name__ == '__main__':
    unittest.main()
