"""The live SLAM source (msqto_sim/slam_original.py) on our side of the ZeroMQ link, with no
container: the 24-beam ring, the degraded odometry, the corrected pose T o odometry, and the
offline replay of guide 4 (tools/tof_replay.py) from a dry-run flight's <log>_tof.csv."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
from msqto_sim import se2  # noqa: E402
from msqto_sim.slam_original import (EMPTY, RING_N, GraphSlamSourceConfig,  # noqa: E402
                                     OriginalGraphSlamSource, ring24)


class FakeOdom:
    """Guide 4 stand-in: flies +x at 1 m/s, heading 0."""
    def __init__(self):
        self.t = 0.0

    def start(self):
        pass

    def get(self):
        st = {'t': self.t, 'pos': (self.t, 0.0, 0.8), 'vel': (1.0, 0.0, 0.0),
              'yaw': 0.0, 'roll': 0.0, 'pitch': 0.0}
        self.t += 0.02
        return st, 0.0


class NoFrames:
    def frames(self):
        return {}                  # nothing to send: the source never touches ZeroMQ


class Ring(unittest.TestCase):
    def test_beams(self):
        r = ring24([(1.0, 0.0), (0.0, 0.5), (-2.0, 0.0), (1.2, 0.01)])
        self.assertEqual(len(r), RING_N)
        self.assertAlmostEqual(r[12], 1.0)            # straight ahead: beam 12 (+7.5 deg), nearest kept
        self.assertAlmostEqual(r[18], 0.5)            # left: +90 deg
        self.assertAlmostEqual(r[0], 2.0)             # behind: -172.5 deg
        self.assertEqual(r.count(EMPTY), RING_N - 3)


class Source(unittest.TestCase):
    def run_for(self, cfg, steps=100):
        src = OriginalGraphSlamSource(FakeOdom(), NoFrames(), cfg)
        for _ in range(steps):
            st, _ = src.get()
        return src, st

    def test_odometry_alone_until_slam_answers(self):
        _, st = self.run_for(GraphSlamSourceConfig())
        self.assertAlmostEqual(st['pos'][0], 1.98, places=6)
        self.assertAlmostEqual(st['yaw'], 0.0, places=6)

    def test_test_degradation(self):
        _, st = self.run_for(GraphSlamSourceConfig(odom_scale=0.05, gyro_bias_dps=1.0))
        self.assertAlmostEqual(math.hypot(*st['pos'][:2]), 1.05 * 1.98, delta=0.01)   # 5 % long
        self.assertAlmostEqual(st['yaw'], 1.98, delta=0.01)                           # 1 deg/s
        self.assertAlmostEqual(math.hypot(*st['vel'][:2]), 1.05, places=6)

    def test_corrected_pose_is_T_o_odometry(self):
        src, _ = self.run_for(GraphSlamSourceConfig())
        src.T = (0.5, -0.2, math.radians(10))         # as if the original had answered
        st, _ = src.get()
        x, y, yaw = se2.compose(src.T, src.odom_pose)
        self.assertAlmostEqual(st['pos'][0], x)
        self.assertAlmostEqual(st['pos'][1], y)
        self.assertAlmostEqual(math.radians(st['yaw']), yaw)
        self.assertAlmostEqual(math.degrees(math.atan2(st['vel'][1], st['vel'][0])), 10.0, places=6)


class Replay(unittest.TestCase):
    def tearDown(self):
        import dry_run
        dry_run.uninstall()

    def test_tof_log_replays_to_the_same_estimate(self):
        sys.path.insert(0, str(SIM / 'tools'))
        import dry_run
        import tof_replay
        from msqto_sim import flight, tof
        from msqto_sim.tof_estimate import ToFEstimator
        drone = dry_run.install(SIM / 'worlds/loop.sdf')
        tof_array = tof.ToFArray()
        est = ToFEstimator(tof_array, imu=drone)
        spec = json.loads((SIM / 'missions/loop.json').read_text())
        with tempfile.TemporaryDirectory() as tmp:
            fl = flight.Flight(cfg=flight.FlightConfig(log_dir=Path(tmp)), tof=tof_array, source=est)
            fl.preflight()
            path = fl.open_log('test')
            fl.arm()
            fl.takeoff(spec['height_m'])
            fl.follow([(w[0], w[1], spec['height_m']) for w in spec['waypoints'][:4]], hold=0.0)
            fl.land()
            fl.close_log()
            (tof_csv,) = est.save(path)
            res, _ = tof_replay.replay(tof_csv)
        fx, fy = (a.x[0] for a in est.f[:2])
        self.assertLess(math.hypot(res[-1][1] - fx, res[-1][2] - fy), 0.05)
        self.assertLess(max(math.hypot(x - tx, y - ty) for _, x, y, tx, ty, _, _ in res), 0.15)


if __name__ == '__main__':
    unittest.main()
