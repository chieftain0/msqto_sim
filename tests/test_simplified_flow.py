"""The simplified flow (fly.py --attitude betaflight --position odom-ekf) with stand-ins for
Betaflight's MSP monitor, Gazebo's truth, guide 4 and the ROS 2 link."""
import math
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from msqto_sim.bf_attitude import BetaflightAttitude  # noqa: E402
from msqto_sim.ros2_odom import Ros2OdomSource  # noqa: E402


class FakeMonitor:
    def __init__(self):
        self.roll, self.pitch, self.yaw = 1.5, -2.0, 270.0
        self.t_att, self.period = time.monotonic(), 0.01


class FakeTruth:
    def start(self):
        pass

    def get(self):
        return {'t': 5.0, 'pos': (0.1, 0.2, 0.3), 'vel': (0, 0, 0),
                'roll': 1.4, 'pitch': -2.1, 'yaw': 0.0}, 0.0


class FakeGuide4:
    LOG_COLUMNS = ['est_std_x']

    def __init__(self):
        self.st = {'t': 10.0, 'pos': (1.0, 2.0, 0.5), 'vel': (0.0, 0.3, 0.05), 'yaw': 90.0,
                   'roll': 0.0, 'pitch': 0.0}

    def get(self):
        return dict(self.st), 0.0

    def log_values(self):
        return ['0.01']


class FakeLink:
    def __init__(self):
        self.lock, self.odom, self.sent = threading.Lock(), None, []

    def send(self, kind, t, a, b, c=0.0):
        self.sent.append((kind, t, a, b, c))


class TestBetaflightAttitude(unittest.TestCase):
    def test_conventions(self):
        mon = FakeMonitor()
        att = BetaflightAttitude(monitor=mon, truth=FakeTruth())
        att.start()
        st, _ = att.get()
        self.assertEqual((st['roll'], st['pitch']), (1.5, -2.0))
        self.assertAlmostEqual(st['yaw'], 0.0)                  # the heading at start is yaw 0
        mon.yaw = 275.0                                         # compass: 5 deg clockwise
        self.assertAlmostEqual(att.get()[0]['yaw'], -5.0)       # ours: counter-clockwise
        mon.yaw = 80.0                                          # wraps through north
        self.assertAlmostEqual(att.get()[0]['yaw'], -170.0)  # 170 deg clockwise
        self.assertEqual(st['pos'], (0.1, 0.2, 0.3))            # Gazebo's, for the log only
        self.assertEqual(len(att.log_values()), len(att.LOG_COLUMNS))


class TestRos2Odom(unittest.TestCase):
    def test_sends_pose_and_velocity_falls_back_without_ekf(self):
        g4, link = FakeGuide4(), FakeLink()
        src = Ros2OdomSource(g4, link)
        st, _ = src.get()
        self.assertEqual(st['pos'], (1.0, 2.0, 0.5))           # no EKF output yet: guide 4
        kind, _, vx, vy, _ = link.sent[0]
        self.assertEqual(kind, 0)
        self.assertAlmostEqual(vx, 0.3)                         # world +y at yaw 90 = body +x
        self.assertAlmostEqual(vy, 0.0)
        self.assertEqual(link.sent[1][0], 3)
        self.assertEqual(link.sent[1][2:4], (1.0, 2.0))
        self.assertAlmostEqual(link.sent[1][4], math.pi / 2)
        self.assertEqual(src.fallbacks, 1)
        self.assertEqual(len(src.log_values()), len(src.LOG_COLUMNS))

    def test_flies_on_ekf_keeps_guide4_height(self):
        g4, link = FakeGuide4(), FakeLink()
        src = Ros2OdomSource(g4, link)
        link.odom = (9.95, 1.1, 2.1, math.pi / 2, 0.4, 0.0, 0.0)
        st, _ = src.get()
        self.assertEqual(st['pos'], (1.1, 2.1, 0.5))
        self.assertAlmostEqual(st['yaw'], 90.0)
        self.assertAlmostEqual(st['vel'][0], 0.0)
        self.assertAlmostEqual(st['vel'][1], 0.4)
        self.assertEqual(st['vel'][2], 0.05)
        self.assertEqual(len(src.log_values()), len(src.LOG_COLUMNS))
        link.odom = (9.0, 1.1, 2.1, 0.0, 0.0, 0.0, 0.0)         # 1 s old: stale
        st, _ = src.get()
        self.assertEqual(st['pos'], (1.0, 2.0, 0.5))
        self.assertEqual(src.fallbacks, 1)


if __name__ == '__main__':
    unittest.main()
