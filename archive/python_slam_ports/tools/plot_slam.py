#!/usr/bin/env python3
"""How good was graph SLAM? (flights with --estimator graphslam)

  python3 tools/plot_slam.py logs/flight_waypoints_<time>.csv [--world worlds/loop.sdf]

Prints the horizontal position error against Gazebo's truth (RMSE, max) of
  odometry     the ToF + IMU estimate SLAM starts from (guide 4), with any test
               errors added (--odom-scale, --gyro-bias-dps)
  SLAM         what the controller flew on (odometry corrected by graph SLAM)
and the map error (distance of each SLAM map point to the nearest real wall), plus the
error per axis (x, y, z) and of the heading. Writes <log>_slamplot.png (needs
matplotlib): top view with the walls (cut at flight height), true / odometry / SLAM
paths, the SLAM map; x, y, z and yaw against time with Gazebo's truth; and the
horizontal error over time with the loop closures.

Yaw truth: Gazebo's attitude reaches the log through Betaflight (bf_yaw); the drone's
start yaw is taken as 0 in both. Height: SLAM does not change it (down ToF, guide 4),
so odometry and SLAM share the z line.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))


def rmse(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else math.nan


def footprint(o, z=0.8):
    """The obstacle's outline cut at height z, as a matplotlib patch (or None)."""
    from matplotlib.patches import Circle, Polygon
    lz = o.pose.inverse_apply((o.pose.t[0], o.pose.t[1], z))[2]
    if o.kind == 'box':
        hx, hy, _ = o.half_extents()
        pts = [o.pose.apply((sx * hx, sy * hy, lz))[:2] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        return Polygon(pts, color='0.75')
    r, length = o.size
    if abs(lz) > length / 2:
        return None
    if o.kind == 'cone':
        r = r * (length / 2 - lz) / length
    return Circle(o.pose.t[:2], r, color='0.75')


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('--world', type=Path, default=SIM / 'worlds/loop.sdf',
                    help='world the flight was in, for the walls and the map error (default loop)')
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.log, newline='')))
    if not rows or 'odom_x' not in rows[0]:
        raise SystemExit('this log has no SLAM columns: fly with --estimator graphslam')
    rows = [r for r in rows if r['odom_x'] != 'nan' and r['phase'] not in ('takeoff', 'land')]
    t = [float(r['t_s']) for r in rows]
    true = [(float(r['true_x']), float(r['true_y'])) for r in rows]
    slam = [(float(r['x']), float(r['y'])) for r in rows]
    odom = [(float(r['odom_x']), float(r['odom_y'])) for r in rows]
    e_slam = [math.dist(a, b) for a, b in zip(slam, true)]
    e_odom = [math.dist(a, b) for a, b in zip(odom, true)]
    stem = str(args.log)[:-4]
    map_pts = []
    if Path(stem + '_slam_map.csv').exists():
        map_pts = [(float(r['x']), float(r['y'])) for r in csv.DictReader(open(stem + '_slam_map.csv'))]
    obstacles = []
    if args.world.exists():
        from msqto_sim import planner
        obstacles = [o for o in planner.load_obstacles(args.world) if not o.name.startswith('ground/')]
    print(f'{len(rows)} samples, {t[-1] - t[0]:.0f} s, {rows[-1]["slam_kf"]} keyframes, '
          f'{rows[-1]["slam_lines"]} wall lines, {rows[-1]["slam_loops"]} loop closures, '
          f'max SLAM lag {max(int(r["slam_lag"]) for r in rows)} frames')
    z_true = [float(r['true_z']) for r in rows]
    z_est = [float(r['z']) for r in rows]
    yaw0 = (float(rows[0]['bf_yaw']), float(rows[0]['yaw_deg']))
    yaw_true = [wrap(float(r['bf_yaw']) - yaw0[0]) for r in rows]
    yaw_slam = [wrap(float(r['yaw_deg']) - yaw0[1]) for r in rows]
    yaw_odom = [wrap(float(r['odom_yaw']) - yaw0[1]) for r in rows]
    print(f'{"":22s} {"RMSE cm":>8s} {"max cm":>8s} {"x cm":>7s} {"y cm":>7s} {"z cm":>7s} {"yaw deg":>8s}')
    for name, est, e, yaw in (('odometry (guide 4)', odom, e_odom, yaw_odom),
                              ('graph SLAM (flown on)', slam, e_slam, yaw_slam)):
        ex = rmse([a[0] - b[0] for a, b in zip(est, true)])
        ey = rmse([a[1] - b[1] for a, b in zip(est, true)])
        ez = rmse([a - b for a, b in zip(z_est, z_true)])
        eyaw = rmse([wrap(a - b) for a, b in zip(yaw, yaw_true)])
        print(f'{name:22s} {rmse(e) * 100:8.1f} {max(e) * 100:8.1f} {ex * 100:7.1f} {ey * 100:7.1f} '
              f'{ez * 100:7.1f} {eyaw:8.1f}')
    print('(RMSE/max: horizontal distance; z from the down ToF, the same for both)')
    if map_pts and obstacles:
        d = [min(o.distance((x, y, 0.8)) for o in obstacles) for x, y in map_pts[::3]]
        print(f'{"map points to walls":22s} {rmse(d) * 100:8.1f}')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig = plt.figure(figsize=(16, 10))
    gs = fig.add_gridspec(5, 2, width_ratios=[1.15, 1])
    a = fig.add_subplot(gs[:3, 0])
    for o in obstacles:
        patch = footprint(o)
        if patch is not None:
            a.add_patch(patch)
    if map_pts:
        a.plot(*zip(*map_pts[::2]), '.', ms=1, color='C0', alpha=0.4, label='SLAM map')
    a.plot(*zip(*true), 'k-', lw=1.2, label='truth (Gazebo)')
    a.plot(*zip(*odom), '-', color='C3', lw=1, label='odometry')
    a.plot(*zip(*slam), '--', color='C0', lw=1.2, label='graph SLAM (flown on)')
    a.plot([float(r['sp_x']) for r in rows], [float(r['sp_y']) for r in rows], ':', color='C2', lw=0.8,
           label='setpoint')
    a.set(xlabel='x (m)', ylabel='y (m)', title='Top view (obstacles cut at 0.8 m)')
    a.set_aspect('equal', adjustable='datalim')
    a.grid(alpha=0.3)
    a.legend(fontsize=7, loc='upper right')

    a = fig.add_subplot(gs[3:, 0])
    a.plot(t, [v * 100 for v in e_odom], color='C3', lw=1, label='odometry')
    a.plot(t, [v * 100 for v in e_slam], color='C0', lw=1, label='graph SLAM')
    loops = [int(r['slam_loops']) for r in rows]
    for i in range(1, len(rows)):
        if loops[i] > loops[i - 1]:
            a.axvline(t[i], color='C1', lw=0.8, alpha=0.6)
    a.set(xlabel='time (s)', ylabel='horizontal error (cm)', title='Error vs truth (orange: loop closures)')
    a.grid(alpha=0.3)
    a.legend(fontsize=8)

    series = [('x (m)', [p[0] for p in true], [p[0] for p in odom], [p[0] for p in slam]),
              ('y (m)', [p[1] for p in true], [p[1] for p in odom], [p[1] for p in slam]),
              ('z (m)', z_true, None, z_est),
              ('yaw (deg)', yaw_true, yaw_odom, yaw_slam)]
    right = gs[:, 1].subgridspec(4, 1)
    first = None
    for k, (label, tr, od, sl) in enumerate(series):
        a = fig.add_subplot(right[k], sharex=first)
        first = first or a
        a.plot(t, tr, 'k-', lw=1.2, label='truth')
        if od is not None:
            a.plot(t, od, '-', color='C3', lw=1, label='odometry')
        a.plot(t, sl, '--', color='C0', lw=1.2, label='graph SLAM' if od is not None else 'estimate (down ToF)')
        a.set_ylabel(label)
        a.grid(alpha=0.3)
        a.legend(fontsize=7, loc='upper right')
        if k == 0:
            a.set_title('State estimate vs truth')
    a.set_xlabel('time (s)')
    fig.suptitle(f'{args.log.name}: graph SLAM on ToF + IMU odometry')
    fig.tight_layout()
    out = stem + '_slamplot.png'
    fig.savefig(out, dpi=110)
    print('Plot:', out)


if __name__ == '__main__':
    main()
