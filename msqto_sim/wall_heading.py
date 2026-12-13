"""Heading from straight walls (the Manhattan / straight-walls assumption), as a yaw
measurement for robot_localization's map EKF: fly.py ... --position ros2 --wall-heading.

Indoors, most walls run along two perpendicular directions. Line the map up with them
(x, y) and every straight wall lies at 0, 90, 180 or 270 deg in the map. So when the drone
sees a straight wall at angle phi in its own frame, its heading must be (k * 90 deg - phi)
for some k: the k nearest the current heading estimate gives a heading measurement that does
not drift (the gyro does). Only modulo 90 deg, so it needs the heading already right to
within +-45 deg (after the ground gyro calibration it drifts ~2 deg per flight).

  walls(points)                 straight runs of one SLAM frame's horizontal ToF points
                                (body frame) -> their directions phi (rad, mod pi)
  heading(phis, yaw_ref)        -> one yaw measurement near yaw_ref, or None

Walls that are not axis-aligned (a slanted wall, a pillar's face) give a measurement far
from the estimate: dropped here (gate) and again by the EKF's outlier test
(pose1_rejection_threshold in ros2_localization/config/ekf.yaml).
"""
import math

QUARTER = math.pi / 2


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def walls(points, min_points=3, max_gap=0.6, min_span=0.25, max_rms=0.015):
    """Straight-line runs of consecutive points (the frame lists them sensor by sensor,
    zone column by column, so a wall seen by one sensor is a run). Returns
    [(phi, span, rms)], phi = the run's direction in the body frame (rad, in [-pi/2, pi/2))."""
    runs, cur = [], []
    for p in points:
        if cur and math.dist(cur[-1], p) > max_gap:
            runs.append(cur)
            cur = []
        cur.append(p)
    if cur:
        runs.append(cur)
    out = []
    for run in runs:
        if len(run) < min_points:
            continue
        n = len(run)
        mx = sum(x for x, _ in run) / n
        my = sum(y for _, y in run) / n
        sxx = sum((x - mx) ** 2 for x, _ in run)
        syy = sum((y - my) ** 2 for _, y in run)
        sxy = sum((x - mx) * (y - my) for x, y in run)
        phi = 0.5 * math.atan2(2 * sxy, sxx - syy)          # principal direction
        c, s = math.cos(phi), math.sin(phi)
        along = [(x - mx) * c + (y - my) * s for x, y in run]
        across = [-(x - mx) * s + (y - my) * c for x, y in run]
        span = max(along) - min(along)
        rms = math.sqrt(sum(d * d for d in across) / n)
        if span >= min_span and rms <= max_rms:
            out.append((wrap(2 * phi) / 2, span, rms))
    return out


def heading(phis, yaw_ref, gate=math.radians(10)):
    """Yaw measurement from wall directions phis (body frame), resolved to the multiple of
    90 deg nearest yaw_ref; walls further than gate from yaw_ref are dropped. The median
    of what is left, or None."""
    meas = []
    for phi in phis:
        world = yaw_ref + phi
        axis = round(world / QUARTER) * QUARTER
        m = axis - phi
        if abs(wrap(m - yaw_ref)) <= gate:
            meas.append(yaw_ref + wrap(m - yaw_ref))
    if not meas:
        return None
    meas.sort()
    k = len(meas)
    return wrap(meas[k // 2] if k % 2 else 0.5 * (meas[k // 2 - 1] + meas[k // 2]))
