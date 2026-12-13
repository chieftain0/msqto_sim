"""Corner detector: port of NanoSLAM corner_detector.c (corner_detected_hough).

A Hough transform votes every frame point into (angle, distance) line bins; bins with
more than `min_on_line` points are lines; two lines 60..120 deg apart = a corner. The
drone takes a reference scan at corners because two walls at an angle fix the position
in both directions (a straight wall only fixes one).

The original thresholds (15 points per frame, > 5 points on a line) are for 4 x 8 = 32
points per frame; `scale` = points per frame / 32 shrinks them for 4 x 4 zones.
"""
import math

THETA_LEN, RHO_LEN = 18, 32


def corner_detected(points, scale=1.0):
    min_points = max(4, round(15 * scale))
    min_on_line = max(2, round(5 * scale))
    if len(points) < min_points:
        return False
    thetas = [math.radians(i * 180.0 / THETA_LEN - 90.0) for i in range(THETA_LEN)]
    rho_step = 3.0 / (RHO_LEN - 1)
    lines = []
    for th in thetas:
        c, s = math.cos(th), math.sin(th)
        votes = [0] * (RHO_LEN - 1)
        for x, y in points:
            rho = y * c - x * s
            idx = math.floor((rho + 1.5) / rho_step)
            if 0 <= idx < RHO_LEN - 1:
                votes[idx] += 1
        lines += [th for v in votes if v > min_on_line]
        if len(lines) >= 30:                 # as the original: too many lines = clutter
            return False
    lo, hi = math.pi / 2 - math.pi / 6, math.pi / 2 + math.pi / 6
    return any(lo < abs(a - b) < hi for a in lines for b in lines)
