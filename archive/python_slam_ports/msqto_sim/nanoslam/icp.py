"""Point-to-point ICP in 2D, as described in the NanoSLAM paper (Sec. V-A).

Each iteration: pair every point of `cur` with its nearest neighbour in `ref`, drop
pairs further apart than `max_dist`, then solve in closed form for the rotation and
shift that best overlay the pairs (centre both sets, cross-covariance, the 2D case of
the SVD solution), and apply it. NanoSLAM runs a fixed number of iterations (24 on the
drone) so the run time is predictable.

The nearest-neighbour search uses a grid of `max_dist` cells instead of NanoSLAM's
brute force over all pairs: same pairs, much faster in Python.
"""
import math

from . import se2


class _Grid:
    def __init__(self, pts, cell):
        self.cell, self.cells = cell, {}
        for p in pts:
            self.cells.setdefault((math.floor(p[0] / cell), math.floor(p[1] / cell)), []).append(p)

    def nearest(self, p):
        cx, cy = math.floor(p[0] / self.cell), math.floor(p[1] / self.cell)
        best, best_d2 = None, math.inf
        for i in (cx - 1, cx, cx + 1):
            for j in (cy - 1, cy, cy + 1):
                for q in self.cells.get((i, j), ()):
                    d2 = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2
                    if d2 < best_d2:
                        best, best_d2 = q, d2
        return best, best_d2


def icp(ref, cur, init=(0.0, 0.0, 0.0), iterations=24, max_dist=0.3):
    """Align point list `cur` onto `ref` (both [(x, y)]).

    Returns (T, rms, matched): T = (dx, dy, dyaw) such that se2.apply(T, p) moves a
    `cur` point onto `ref`; rms = root-mean-square distance of the final pairs (m);
    matched = fraction of `cur` points that found a partner within max_dist."""
    if not ref or not cur:
        return init, math.inf, 0.0
    grid = _Grid(ref, max_dist)
    T = tuple(init)
    pairs = []
    for _ in range(iterations):
        moved = [se2.apply(T, p) for p in cur]
        pairs = []
        for p in moved:
            q, d2 = grid.nearest(p)
            if q is not None and d2 <= max_dist * max_dist:
                pairs.append((p, q))
        if len(pairs) < 3:
            return T, math.inf, len(pairs) / len(cur)
        n = len(pairs)
        mpx = sum(p[0] for p, _ in pairs) / n
        mpy = sum(p[1] for p, _ in pairs) / n
        mqx = sum(q[0] for _, q in pairs) / n
        mqy = sum(q[1] for _, q in pairs) / n
        sxx = sxy = syx = syy = 0.0
        for p, q in pairs:
            ax, ay, bx, by = p[0] - mpx, p[1] - mpy, q[0] - mqx, q[1] - mqy
            sxx += ax * bx
            sxy += ax * by
            syx += ay * bx
            syy += ay * by
        th = math.atan2(sxy - syx, sxx + syy)
        c, s = math.cos(th), math.sin(th)
        step = (mqx - (c * mpx - s * mpy), mqy - (s * mpx + c * mpy), th)
        T = se2.compose(step, T)
    moved = [se2.apply(T, p) for p in cur]
    d2s = [d2 for d2 in (grid.nearest(p)[1] for p in moved) if d2 <= max_dist * max_dist]
    rms = math.sqrt(sum(d2s) / len(d2s)) if d2s else math.inf
    return T, rms, len(d2s) / len(cur)


def constraint_ratio(pts, radius=0.12):
    """How well a scan pins down position in BOTH directions, 0..1 (msqto addition,
    not in NanoSLAM).

    Estimates the wall direction at every point (principal axis of its neighbours
    within `radius`) and sums the wall normals n n^T. Walls in several directions (a
    corner) give two similar eigenvalues -> ratio near 1; only parallel walls (a
    corridor) give a near-zero smallest eigenvalue -> ratio near 0: the scan can
    slide along the corridor and still fit, so an ICP match says nothing about
    position along it."""
    grid = _Grid(pts, radius)
    sxx = sxy = syy = 0.0
    count = 0
    for p in pts:
        cx, cy = math.floor(p[0] / radius), math.floor(p[1] / radius)
        nb = [q for i in (cx - 1, cx, cx + 1) for j in (cy - 1, cy, cy + 1)
              for q in grid.cells.get((i, j), ()) if math.dist(p, q) <= radius]
        if len(nb) < 4:
            continue
        mx, my = sum(q[0] for q in nb) / len(nb), sum(q[1] for q in nb) / len(nb)
        a = sum((q[0] - mx) ** 2 for q in nb)
        b = sum((q[0] - mx) * (q[1] - my) for q in nb)
        c = sum((q[1] - my) ** 2 for q in nb)
        wall = 0.5 * math.atan2(2 * b, a - c)          # principal axis = wall direction
        nx, ny = -math.sin(wall), math.cos(wall)
        sxx += nx * nx
        sxy += nx * ny
        syy += ny * ny
        count += 1
    if count < 10:
        return 0.0
    tr, det = sxx + syy, sxx * syy - sxy * sxy
    disc = math.sqrt(max(0.0, tr * tr / 4 - det))
    lo, hi = tr / 2 - disc, tr / 2 + disc
    return lo / hi if hi > 0 else 0.0
