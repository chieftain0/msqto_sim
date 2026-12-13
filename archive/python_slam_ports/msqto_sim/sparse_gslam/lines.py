"""Wall line segments from a multiscan (paper Sec. III-A.3).

The original runs split-and-merge on the multiscan, which works because its points
come from one sweeping sensor in scan order. Ours come from four sensors and several
frames, so the order means little; sequential RANSAC finds the same thing (the
dominant straight walls) without needing an order:
  1. try random point pairs, keep the line with the most points within `inlier_dist`
  2. least-squares (total least squares) fit of those points -> (rho, alpha)
  3. cut it where consecutive points along the line are more than `max_gap` apart;
     keep pieces with >= `min_points` points and >= `min_length` long
  4. remove the points and repeat until no line has enough points
Lines are in polar form: the line is {p : p . (cos a, sin a) = rho}, rho >= 0.
"""
import math
import random
from dataclasses import dataclass


@dataclass
class Segment:
    rho: float
    alpha: float
    cov: tuple          # ((var_rho, cov), (cov, var_alpha))
    start: tuple        # endpoints (x, y), same frame as the points
    end: tuple
    n: int


def to_polar(p1, p2):
    """Polar line through two points."""
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    alpha = math.atan2(dx, -dy)                     # normal of direction (dx, dy)
    rho = p1[0] * math.cos(alpha) + p1[1] * math.sin(alpha)
    if rho < 0:
        rho, alpha = -rho, alpha + math.pi
    return rho, math.atan2(math.sin(alpha), math.cos(alpha))


def fit(points, sigma):
    """Total-least-squares line fit -> (rho, alpha, cov, rms)."""
    n = len(points)
    mx, my = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points)
    syy = sum((p[1] - my) ** 2 for p in points)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points)
    phi = 0.5 * math.atan2(2 * sxy, sxx - syy)      # direction of the line
    alpha = phi + math.pi / 2
    rho = mx * math.cos(alpha) + my * math.sin(alpha)
    if rho < 0:
        rho, alpha = -rho, alpha + math.pi
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    d = (-math.sin(alpha), math.cos(alpha))
    t_bar = mx * d[0] + my * d[1]                   # centroid's position along the line
    stt = sum(((p[0] - mx) * d[0] + (p[1] - my) * d[1]) ** 2 for p in points)
    res = [p[0] * math.cos(alpha) + p[1] * math.sin(alpha) - rho for p in points]
    rms = math.sqrt(sum(r * r for r in res) / n)
    s2 = max(sigma * sigma, rms * rms)
    var_a = s2 / max(stt, 1e-6)
    cov = ((s2 / n + t_bar * t_bar * var_a, t_bar * var_a), (t_bar * var_a, var_a))
    return rho, alpha, cov, rms


def extract(points, inlier_dist=0.04, min_points=10, min_length=0.5, max_gap=0.3,
            sigma=0.03, iterations=60, seed=0):
    rng = random.Random(seed)
    remaining = list(points)
    segments = []
    while len(remaining) >= min_points:
        best, best_in = None, []
        for _ in range(iterations):
            a, b = rng.sample(remaining, 2)
            if math.dist(a, b) < 0.15:
                continue
            rho, alpha = to_polar(a, b)
            c, s = math.cos(alpha), math.sin(alpha)
            inl = [p for p in remaining if abs(p[0] * c + p[1] * s - rho) <= inlier_dist]
            if len(inl) > len(best_in):
                best, best_in = (rho, alpha), inl
        if best is None or len(best_in) < min_points:
            break
        rho, alpha, _, _ = fit(best_in, sigma)
        c, s = math.cos(alpha), math.sin(alpha)
        inl = [p for p in remaining if abs(p[0] * c + p[1] * s - rho) <= inlier_dist]
        if len(inl) < min_points:
            inl = best_in
        dvec = (-s, c)
        inl.sort(key=lambda p: p[0] * dvec[0] + p[1] * dvec[1])
        piece = [inl[0]]
        pieces = []
        for p, q in zip(inl, inl[1:]):
            if (q[0] - p[0]) * dvec[0] + (q[1] - p[1]) * dvec[1] > max_gap:
                pieces.append(piece)
                piece = []
            piece.append(q)
        pieces.append(piece)
        for pc in pieces:
            if len(pc) < min_points:
                continue
            r, a, cov, rms = fit(pc, sigma)
            ca, sa = math.cos(a), math.sin(a)
            dv = (-sa, ca)
            ts = [p[0] * dv[0] + p[1] * dv[1] for p in pc]
            t0, t1 = min(ts), max(ts)
            if t1 - t0 < min_length or rms > inlier_dist:
                continue
            foot = (r * ca, r * sa)
            segments.append(Segment(r, a, cov, (foot[0] + t0 * dv[0], foot[1] + t0 * dv[1]),
                                    (foot[0] + t1 * dv[0], foot[1] + t1 * dv[1]), len(pc)))
        used = set(map(id, inl))
        remaining = [p for p in remaining if id(p) not in used]
    return segments
