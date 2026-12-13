#!/usr/bin/env python3
"""Offline checks for msqto_sim/sparse_gslam (graph SLAM for sparse sensing).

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

from msqto_sim.nanoslam import se2  # noqa: E402
from msqto_sim.sparse_gslam import lines  # noqa: E402
from msqto_sim.sparse_gslam.landmarks import LandmarkGraph, OdomProp, chi2_quantile  # noqa: E402
from msqto_sim.sparse_gslam.submaps import Submap  # noqa: E402


def wall_points(rng, noise=0.01):
    """A corridor corner: walls y = -0.5 and y = +0.5 (x 0..2) and x = 2 (y -0.5..0.5)."""
    pts = [(x * 0.04, -0.5 + rng.gauss(0, noise)) for x in range(50)]
    pts += [(x * 0.04, 0.5 + rng.gauss(0, noise)) for x in range(50)]
    pts += [(2.0 + rng.gauss(0, noise), -0.5 + y * 0.04) for y in range(26)]
    return pts


class Lines(unittest.TestCase):
    def test_extracts_the_walls(self):
        segs = lines.extract(wall_points(random.Random(1)), seed=1)
        found = sorted((round(s.rho, 2), round(math.degrees(s.alpha))) for s in segs)
        self.assertEqual(len(segs), 3, found)
        for rho, deg in [(0.5, -90), (0.5, 90), (2.0, 0)]:
            self.assertTrue(any(abs(r - rho) < 0.02 and abs(d - deg) <= 1 for r, d in found), found)

    def test_polar_and_fit_agree(self):
        rho, alpha = lines.to_polar((1.0, -1.0), (1.0, 1.0))
        self.assertAlmostEqual(rho, 1.0)
        self.assertAlmostEqual(alpha, 0.0)
        r, a, cov, rms = lines.fit([(1.0, y * 0.1) for y in range(-10, 11)], 0.01)
        self.assertAlmostEqual(r, 1.0, places=6)
        self.assertAlmostEqual(a, 0.0, places=6)
        self.assertGreater(cov[0][0], 0)
        self.assertGreater(cov[1][1], 0)


class LandmarkGraphTest(unittest.TestCase):
    def test_walls_correct_odometry_drift(self):
        """Fly along a straight wall with a 3 deg/m heading drift: the line edges must pull
        the keyframes back onto a straight path."""
        g = LandmarkGraph(window=12)
        prop = OdomProp(0.1, 0.1, 0.03)
        true = [(0.5 * k, 0.0, 0.0) for k in range(10)]
        est = true[0]
        g.add_keyframe(est)
        seg0 = lines.Segment(0.5, math.pi / 2, ((1e-4, 0), (0, 1e-4)), (-0.5, 0.5), (0.5, 0.5), 20)
        g.add_observations(0, [seg0])          # the fixed first keyframe anchors the wall
        for k in range(1, len(true)):
            z = (0.5, 0.0, math.radians(1.5))                 # drifting odometry
            prop.reset()
            prop.step(z)
            est = se2.compose(g.poses[-1], z)
            g.add_keyframe(est, z, prop.cov)
            # the wall y = +0.5 seen from the TRUE pose, as a segment in the keyframe's frame
            seg = lines.Segment(0.5, math.pi / 2, ((1e-4, 0), (0, 1e-4)), (-0.5, 0.5), (0.5, 0.5), 20)
            g.add_observations(k, [seg])
        drift = max(abs(p[1] - t[1]) for p, t in zip(g.poses, true))
        heading = max(abs(p[2]) for p in g.poses)
        self.assertLess(drift, 0.05)
        self.assertLess(heading, math.radians(2))

    def test_manhattan_prior_fixes_heading(self):
        """A long flight with 1.5 deg/keyframe heading drift past a series of walls: every
        5 keyframes the wall in view changes (another wall, 0.4 m further away), so each
        new line is first measured from an already drifted heading. Without the prior the
        heading error builds up wall after wall; with the right-angle prior every new line
        is pulled back to 90 deg, and the heading with it."""
        def fly(manhattan):
            g = LandmarkGraph(window=12, manhattan_std=math.radians(2) if manhattan else None)
            prop = OdomProp(0.1, 0.1, 0.03)
            g.add_keyframe((0.0, 0.0, 0.0))
            true_heading = 0.0
            for k in range(1, 40):
                z = (0.5, 0.0, math.radians(1.5))                  # odometry turns, the drone does not
                prop.reset()
                prop.step(z)
                g.add_keyframe(se2.compose(g.poses[-1], z), z, prop.cov)
                rho = 0.5 + 0.4 * ((k // 5) % 2)                  # a different wall every 5 keyframes
                seg = lines.Segment(rho, math.pi / 2 - true_heading, ((1e-4, 0), (0, 1e-4)),
                                    (-0.5, rho), (0.5, rho), 20)
                g.add_observations(k, [seg])
            return abs(g.poses[-1][2])
        without, with_prior = fly(False), fly(True)
        self.assertGreater(without, math.radians(10))        # ~18 deg
        self.assertLess(with_prior, math.radians(5))         # ~3 deg
        self.assertLess(with_prior, without / 4)

    def test_chi2_quantile(self):
        self.assertAlmostEqual(chi2_quantile(10, 0.99), 23.21, delta=0.2)
        self.assertAlmostEqual(chi2_quantile(100, 0.99), 135.8, delta=0.5)


class SubmapMatching(unittest.TestCase):
    def test_many_hits_in_one_cell(self):
        # A drone hovering in place hits one cell >840 times: used to overflow.
        sm = Submap(0, [(0.05, 0.05)] * 2000)
        self.assertAlmostEqual(max(sm.grid.values()), 1.0)

    def test_finds_offset(self):
        rng = random.Random(2)
        sm = Submap(0, wall_points(rng))
        truth = (0.15, -0.1, math.radians(4))
        query = [se2.apply(se2.inverse(truth), p) for p in wall_points(rng)]
        score, pose = sm.match(query, (0.0, 0.0, 0.0))
        self.assertGreater(score, 0.7)
        self.assertAlmostEqual(pose[0], truth[0], delta=0.04)
        self.assertAlmostEqual(pose[1], truth[1], delta=0.04)
        self.assertAlmostEqual(pose[2], truth[2], delta=math.radians(1.5))

    def test_wrong_place_scores_low(self):
        rng = random.Random(3)
        sm = Submap(0, wall_points(rng))
        elsewhere = [(x * 0.04, 1.6 + rng.gauss(0, 0.01)) for x in range(50)]   # a wall that isn't there
        score, _ = sm.match(elsewhere, (0.0, 0.0, 0.0), lin=0.3)
        self.assertLess(score, 0.7)


class EndToEnd(unittest.TestCase):
    def test_loop_world(self):
        """150 s in worlds/loop.sdf: graph SLAM must clearly beat odometry alone."""
        import slam_sim
        res = slam_sim.run(slam_sim.SimConfig(seed=2, method='graphslam'), quiet=True)
        self.assertGreaterEqual(len(res['loops']), 3)
        self.assertEqual(res['collisions'], 0)
        self.assertEqual(len(res['scans']), 0)               # never stops to scan
        self.assertLess(res['final_rmse'], 0.6 * res['odom_rmse'])
        self.assertLess(res['map_slam_rmse'], 0.6 * res['map_odom_rmse'])


class GazeboSource(unittest.TestCase):
    """fly.py --estimator graphslam through tools/dry_run.py (the same code Gazebo runs)."""

    def tearDown(self):
        import dry_run
        dry_run.uninstall()

    def test_loop_mission_with_yaw_drift(self):
        import csv
        import json
        import tempfile
        import dry_run
        from msqto_sim import flight, tof
        from msqto_sim.slam_estimate import GraphSlamSource, GraphSlamSourceConfig
        from msqto_sim.sparse_gslam import GraphSlamConfig
        from msqto_sim.tof_estimate import ToFEstimator
        world = SIM / 'worlds/loop.sdf'
        drone = dry_run.install(world)
        tof_array = tof.ToFArray()
        odom = ToFEstimator(tof_array, imu=drone)
        src = GraphSlamSource(odom, tof_array, GraphSlamSourceConfig(gyro_bias_dps=0.1),
                              GraphSlamConfig(manhattan_deg=2.0))
        spec = json.loads((SIM / 'missions/loop.json').read_text())
        with tempfile.TemporaryDirectory() as tmp:
            fl = flight.Flight(cfg=flight.FlightConfig(log_dir=Path(tmp)), tof=tof_array, source=src)
            fl.preflight()
            path = fl.open_log('test')
            fl.arm()
            fl.takeoff(spec['height_m'])
            fl.follow([(w[0], w[1], spec['height_m']) for w in spec['waypoints'][:4]], hold=0.0)
            fl.land()
            fl.close_log()
            slam_csv, map_csv, frames_csv, tof_csv = src.save(path)
            self.assertTrue(Path(slam_csv).exists() and Path(map_csv).exists())
            # guide-4 re-run offline on the logged zones (tools/tof_replay.py) ends where it did
            sys.path.insert(0, str(SIM / 'tools'))
            import tof_replay
            res, _ = tof_replay.replay(tof_csv)
            fx, fy = (a.x[0] for a in odom.f[:2])
            self.assertLess(math.hypot(res[-1][1] - fx, res[-1][2] - fy), 0.05)
            rows = [r for r in csv.DictReader(open(path)) if r['phase'] not in ('takeoff', 'land')]
        e_slam = [math.hypot(float(r['x']) - float(r['true_x']), float(r['y']) - float(r['true_y'])) for r in rows]
        e_odom = [math.hypot(float(r['odom_x']) - float(r['true_x']), float(r['odom_y']) - float(r['true_y']))
                  for r in rows]
        rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))  # noqa: E731
        self.assertGreater(int(rows[-1]['slam_kf']), 20)
        self.assertGreater(int(rows[-1]['slam_lines']), 4)
        self.assertLess(rms(e_slam), 0.5 * rms(e_odom))
        self.assertLess(max(e_slam), 0.15)


if __name__ == '__main__':
    unittest.main()
