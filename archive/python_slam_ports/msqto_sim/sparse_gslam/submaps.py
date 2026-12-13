"""Submaps and correlative scan-to-map matching (paper Sec. III-B.2).

A submap is an occupancy grid (10 cm cells) of the points seen over a few metres of
flight, in the frame of its middle keyframe. A cell hit h times has occupancy
1 - 1 / (1 + (0.7 / 0.3)^h) (Cartographer's hit update, hit probability 0.7); cells
never hit count as 0.1.

Matching a multiscan against a submap = trying every shift and rotation in a window
around the current guess and scoring each by the mean occupancy under the points
(eq. 21). The paper's "approximate match" (eq. 22): look the points up in the grid
after a 3 x 3 max filter, so a point a few centimetres off a wall still scores, which
separates right from wrong matches much better with sparse, noisy data. The max filter
also makes many neighbouring poses score the same, so the best grid pose is only good
to about a cell; it is then refined by ICP against the submap's points (the original
refines with Ceres on a 5 cm grid).

Difference from the original: plain grid search over a +-0.6 m / +-12 deg window
instead of Cartographer's branch-and-bound over +-5 m / +-57 deg; enough for our
drift, much faster in Python.
"""
import math

from ..nanoslam import se2
from ..nanoslam.icp import icp

UNKNOWN = 0.1
HIT_ODDS = 0.7 / 0.3


class Submap:
    def __init__(self, anchor_kf, points, res=0.1):
        self.anchor = anchor_kf
        self.points = points
        self.grid = self._kernel(self._grid(points, res))
        self.res = res

    @staticmethod
    def _grid(points, res):
        hits = {}
        for x, y in points:
            c = (math.floor(x / res), math.floor(y / res))
            hits[c] = hits.get(c, 0) + 1
        # min(h, 60): occupancy is already 1.0 to float precision after ~45 hits, and
        # HIT_ODDS ** h overflows past ~840 (a drone hovering in place, Gazebo 20261130_222103).
        return {c: 1 - 1 / (1 + HIT_ODDS ** min(h, 60)) for c, h in hits.items()}

    @staticmethod
    def _kernel(grid):
        """3 x 3 max filter (the approximate match heuristic)."""
        out = {}
        for (i, j), p in grid.items():
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    c = (i + di, j + dj)
                    if out.get(c, UNKNOWN) < p:
                        out[c] = p
        return out

    def _search(self, grid, res, pts, guess, lin, lin_step, ang, ang_step):
        best = (-1.0, guess)
        n_lin = int(round(lin / lin_step))
        n_ang = int(round(ang / ang_step))
        g = grid.get
        for ka in range(-n_ang, n_ang + 1):
            th = guess[2] + ka * ang_step
            c, s = math.cos(th), math.sin(th)
            rot = [(c * x - s * y, s * x + c * y) for x, y in pts]
            for kx in range(-n_lin, n_lin + 1):
                tx = guess[0] + kx * lin_step
                for ky in range(-n_lin, n_lin + 1):
                    ty = guess[1] + ky * lin_step
                    score = 0.0
                    for x, y in rot:
                        score += g((math.floor((x + tx) / res), math.floor((y + ty) / res)), UNKNOWN)
                    if score > best[0]:
                        best = (score, (tx, ty, se2.wrap(th)))
        return best[0] / len(pts), best[1]

    def match(self, pts, guess, lin=0.6, ang=math.radians(12)):
        """Best pose of the multiscan's frame in this submap's frame near `guess`.
        Returns (score 0..1 from the coarse kernel grid, pose)."""
        if not pts:
            return 0.0, guess
        score, pose = self._search(self.grid, self.res, pts, guess, lin, self.res, ang, math.radians(2))
        refined, rms, matched = icp(self.points, pts, init=pose, iterations=15, max_dist=2 * self.res)
        moved = math.dist(refined[:2], pose[:2])
        if math.isfinite(rms) and matched > 0.5 and moved < 2 * self.res:
            pose = refined
        return score, pose
