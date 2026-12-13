"""wall_heading: straight walls in one frame's ToF points -> a heading (mod 90 deg)."""
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from msqto_sim.wall_heading import heading, walls  # noqa: E402


def wall_points(yaw, dist=0.8, n=4, noise=0.0, rng=None):
    """n points of a wall along world x, dist m ahead (+y), seen from heading yaw (body frame)."""
    pts = []
    for k in range(n):
        wx, wy = -0.3 + 0.2 * k, dist
        if rng:
            wy += rng.gauss(0, noise)
        c, s = math.cos(-yaw), math.sin(-yaw)
        pts.append((c * wx - s * wy, s * wx + c * wy))
    return pts


class TestWallHeading(unittest.TestCase):
    def test_recovers_heading_near_reference(self):
        for true_yaw in (0.0, 0.3, -1.2, 2.9):
            phis = [phi for phi, _, _ in walls(wall_points(true_yaw))]
            self.assertEqual(len(phis), 1)
            h = heading(phis, true_yaw + math.radians(6))       # estimate 6 deg off
            self.assertAlmostEqual(math.remainder(h - true_yaw, 2 * math.pi), 0.0, places=6)

    def test_noise_level(self):
        rng = random.Random(1)
        errs = []
        for _ in range(200):
            phis = [phi for phi, _, _ in walls(wall_points(0.5, noise=0.005, rng=rng))]
            if phis:
                errs.append(math.degrees(heading(phis, 0.5) - 0.5))
        self.assertGreater(len(errs), 150)
        self.assertLess(math.sqrt(sum(e * e for e in errs) / len(errs)), 2.0)

    def test_rejects_curve_and_far_estimate(self):
        ring = [(0.25 * math.cos(a), 0.25 * math.sin(a)) for a in (-0.3, -0.1, 0.1, 0.3)]
        self.assertEqual(walls(ring), [])
        phis = [phi for phi, _, _ in walls(wall_points(0.0))]
        self.assertIsNone(heading(phis, math.radians(30)))      # 30 deg off: gated

    def test_corner_split_by_gap(self):
        pts = wall_points(0.0) + [(5.0, 5.0)]
        self.assertEqual(len(walls(pts)), 1)


if __name__ == '__main__':
    unittest.main()
