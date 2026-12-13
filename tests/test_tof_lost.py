"""Guide-4 (tof_estimate.py): an axis that has drifted further than plane_tol from every wall
matches nothing, so is never "rejected" and never re-synchronised (flight 20261205_100017:
1 m of x drift). It is now declared lost after resync_s and matches with lost_tol."""
import csv
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from msqto_sim.tof import DIRECTIONS  # noqa: E402
from msqto_sim.tof_estimate import AxisFilter, Plane, ToFEstimator, ToFEstimatorConfig  # noqa: E402


def estimator(x_err, std=0.3):
    est = ToFEstimator(tof=None, imu=object(), cfg=ToFEstimatorConfig())
    est.f = [AxisFilter(0.0, std ** 2, 0.6, 0.1) for _ in range(3)]
    est.planes = [Plane(0, 3.0, +1, 'x wall', lo=-1.0, hi=1.0)]
    # drone really at x = 1.0, front ray hits the wall 2 m ahead; estimate is off by x_err
    pos = [1.0 + x_err, 0.0, 0.8]
    hit = ('front', (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 2.0, 5)
    return est, pos, hit


class LostAxis(unittest.TestCase):
    def test_far_off_estimate_matches_nothing_until_lost(self):
        est, pos, hit = estimator(0.5)
        self.assertIsNone(est._plane_of(hit, pos)[0])
        est.lost[0] = True
        self.assertIs(est._plane_of(hit, pos)[0], est.planes[0])

    def test_lost_ignores_wall_too_far_off(self):
        est, pos, hit = estimator(1.5, std=1.0)
        est.lost[0] = True
        self.assertIsNone(est._plane_of(hit, pos)[0])

    def test_declared_lost_after_resync_s_of_unmatched_hits(self):
        est, _, _ = estimator(0.5)
        r = est.cfg.resync_s
        est._track_lost(0, matched=False, seen=5, t=10.0)
        est._track_lost(0, matched=False, seen=5, t=10.0 + r / 2)
        self.assertFalse(est.lost[0])
        est._track_lost(0, matched=False, seen=5, t=10.0 + r)
        self.assertTrue(est.lost[0])
        self.assertEqual(est.lost_count, 1)

    def test_not_lost_when_nothing_seen_or_matched(self):
        est, _, _ = estimator(0.0)
        for k in range(10):
            est._track_lost(0, matched=False, seen=0, t=k)       # open space: no hits
            est._track_lost(1, matched=True, seen=4, t=k)
        self.assertEqual(est.lost, [False, False])


class ZoneLog(unittest.TestCase):
    def test_save_writes_every_sensor_column(self):
        est, _, _ = estimator(0.0)
        est.zone_log = [(1.0, 0.5, -0.5, 10.0, 0.1, 0.2, {'front': [1.0, math.inf, -math.inf]})]
        with tempfile.TemporaryDirectory() as d:
            (path,) = est.save(os.path.join(d, 'flight.csv'))
            with open(path) as f:
                rows = list(csv.DictReader(f))
        self.assertEqual(list(rows[0])[:6], ['t', 'roll', 'pitch', 'yaw', 'true_x', 'true_y'])
        self.assertEqual(set(rows[0]) - {'t', 'roll', 'pitch', 'yaw', 'true_x', 'true_y'}, set(DIRECTIONS))
        self.assertEqual([float(v) for v in rows[0]['front'].split(';')], [1.0, math.inf, -math.inf])
        self.assertEqual(rows[0]['back'], '')


if __name__ == '__main__':
    unittest.main()
