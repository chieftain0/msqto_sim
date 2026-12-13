#!/usr/bin/env python3
"""Offline checks for msqto_sim/nanoslam (no Gazebo, no Betaflight).

  python3 -m unittest discover -s tests -v        (from the simulation/ folder)
"""
import math
import random
import sys
import unittest
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(SIM / 'tools'))

from msqto_sim import planner, tof_model  # noqa: E402
from msqto_sim.nanoslam import FrameExtractor, PoseGraph, icp, se2  # noqa: E402
from msqto_sim.nanoslam.corner import corner_detected  # noqa: E402
from msqto_sim.nanoslam.explore import Explorer  # noqa: E402
from msqto_sim.nanoslam.graph import _skyline_solve  # noqa: E402
from msqto_sim.nanoslam.icp import constraint_ratio  # noqa: E402


def l_shape(step=0.05):
    return ([(x * step, -0.5) for x in range(40)] + [(2.0, -0.5 + y * step) for y in range(30)]
            + [(x * step, 0.5) for x in range(30)])


class SE2(unittest.TestCase):
    def test_compose_inverse(self):
        a, b = (1.0, -2.0, 0.7), (0.3, 0.4, -2.5)
        for v, w in zip(se2.compose(a, se2.inverse(a)), (0, 0, 0)):
            self.assertAlmostEqual(v, w, places=12)
        for v, w in zip(se2.compose(a, se2.between(a, b)), b):
            self.assertAlmostEqual(v, w, places=12)


class ICP(unittest.TestCase):
    def test_recovers_known_offset(self):
        rng = random.Random(1)
        ref = l_shape()
        truth = (0.12, -0.08, math.radians(6))
        cur = [se2.apply(se2.inverse(truth), (x + rng.gauss(0, 0.01), y + rng.gauss(0, 0.01))) for x, y in ref]
        T, rms, matched = icp(ref, cur)
        self.assertAlmostEqual(T[0], truth[0], delta=0.01)
        self.assertAlmostEqual(T[1], truth[1], delta=0.01)
        self.assertAlmostEqual(T[2], truth[2], delta=math.radians(0.5))
        self.assertLess(rms, 0.03)
        self.assertEqual(matched, 1.0)

    def test_constraint_ratio(self):
        corridor = [(x * 0.03, y) for x in range(60) for y in (-0.5, 0.5)]
        self.assertLess(constraint_ratio(corridor), 0.05)
        self.assertGreater(constraint_ratio(l_shape(0.03)), 0.2)


class Graph(unittest.TestCase):
    def test_skyline_matches_dense(self):
        rng = random.Random(2)
        n = 9
        M = [[rng.uniform(-1, 1) if abs(i - j) <= 2 else 0.0 for j in range(n)] for i in range(n)]
        A = [[sum(M[i][k] * M[j][k] for k in range(n)) + (n if i == j else 0) for j in range(n)] for i in range(n)]
        H = {(i, j): A[i][j] for i in range(n) for j in range(i + 1) if A[i][j] != 0.0}
        rhs = [rng.uniform(-1, 1) for _ in range(n)]
        x = _skyline_solve(H, rhs, n)
        for i in range(n):
            self.assertAlmostEqual(sum(A[i][j] * x[j] for j in range(n)), rhs[i], places=9)

    def test_loop_closure_removes_drift(self):
        true, x, y, th = [], 0.0, 0.0, 0.0
        for _ in range(4):
            for _ in range(40):
                true.append((x, y, th))
                x, y = x + 0.1 * math.cos(th), y + 0.1 * math.sin(th)
            th = se2.wrap(th + math.pi / 2)
        true.append(true[0])
        g = PoseGraph()
        g.add_pose(true[0])
        for i in range(1, len(true)):
            d = se2.between(true[i - 1], true[i])
            d = (d[0] * 1.05, d[1], d[2] + math.radians(0.5))       # 5 % scale, 0.5 deg/step
            g.add_pose(se2.compose(g.poses[-1], d))
            g.add_edge(i - 1, i, d)

        def rmse():
            return math.sqrt(sum((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 for a, b in zip(g.poses, true)) / len(true))
        before = rmse()
        g.add_edge(0, len(true) - 1, (0.0, 0.0, 0.0), 20, 20)
        chi2 = g.optimize(5)
        self.assertLess(chi2[-1], chi2[0] / 100)
        self.assertLess(rmse(), before * 0.2)
        self.assertLess(math.hypot(*g.poses[-1][:2]), 0.02)        # the loop is closed


class Frames(unittest.TestCase):
    def setUp(self):
        self.obstacles = [o for o in planner.load_obstacles(SIM / 'worlds/corridor.sdf')
                          if not o.name.startswith('ground/')]

    def test_points_on_corridor_walls(self):
        """Drone at (2, 0.1) in the 1 m corridor, level: points lie on the side walls."""
        zones = tof_model.predict(self.obstacles, (2.0, 0.1, 0.8), 0, 0, 0, zones=True)
        pts = FrameExtractor(max_range=0.8).points(zones)
        self.assertGreaterEqual(len(pts), 6)
        for x, y in pts:                     # body frame: walls at y = +0.4 and -0.6
            self.assertTrue(abs(y - 0.4) < 0.02 or abs(y + 0.6) < 0.02, (x, y))

    def test_corner_detector(self):
        self.assertTrue(corner_detected(l_shape(0.1)))
        self.assertFalse(corner_detected([(x * 0.1, y) for x in range(-10, 10) for y in (-0.5, 0.5)]))


class Exploration(unittest.TestCase):
    def test_centres_in_corridor(self):
        obstacles = [o for o in planner.load_obstacles(SIM / 'worlds/corridor.sdf') if not o.name.startswith('ground/')]
        zones = tof_model.predict(obstacles, (2.0, 0.2, 0.8), 0, 0, 0, zones=True)
        ex = Explorer(tof_model.PARAMS['zones_per_side'])
        for _ in range(30):
            vx, vy = ex.step(zones, 1 / 7.5)
        self.assertGreater(vx, 0.3)             # flies along the corridor
        self.assertLess(vy, 0.0)                # back towards the centre line


class EndToEnd(unittest.TestCase):
    def test_loop_world(self):
        """Two laps of worlds/loop.sdf: NanoSLAM must clearly beat odometry alone."""
        import slam_sim
        res = slam_sim.run(slam_sim.SimConfig(seed=1), quiet=True)
        self.assertGreaterEqual(len(res['loops']), 3)
        self.assertEqual(res['collisions'], 0)
        self.assertLess(res['final_rmse'], 0.6 * res['odom_rmse'])
        self.assertLess(res['map_slam_rmse'], 0.6 * res['map_odom_rmse'])


if __name__ == '__main__':
    unittest.main()
