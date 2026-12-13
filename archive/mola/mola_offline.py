#!/usr/bin/env python3
"""Step B candidate: MOLA LiDAR odometry (ICP, from apt, unchanged) on our recorded ToF
frames, offline, scored against Gazebo's truth. Normally run through
ros2_localization/mola/run_offline.sh, which calls:

  python3 tools/mola_offline.py prepare logs/flight_waypoints_<time>.csv [--world worlds/rooms.sdf]
  python3 tools/mola_offline.py score   logs/flight_waypoints_<time>.csv [--tag NAME]

prepare  writes logs/mola/<stem>/frames.csv: the flight's <log>_frames.csv (what SLAM was
         fed in flight), or, for flights without one, frames ray-cast from the true pose
         (as tools/gslam_original.py does). The container turns it into a ROS 2 bag.
score    reads MOLA's trajectory (logs/mola/<stem>/<tag>.tum), puts its start on the first
         frame's odometry pose and its clock on the flight's, and plots the position ERROR
         against time next to our odometry and the estimate flown on
         (logs/mola/<stem>/<tag>_compare.png).
"""
import argparse
import csv
import math
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM / 'tools'))
import gslam_original as g  # noqa: E402


def mola_dir(log):
    stem = Path(log).stem
    return SIM / 'logs' / 'mola' / stem, stem


def prepare(args):
    d, stem = mola_dir(args.log)
    d.mkdir(parents=True, exist_ok=True)
    src = Path(str(args.log)[:-4] + '_frames.csv')
    if src.exists():
        frames, how = g.frames_from_log(src), f'{src.name} (as flown)'
    else:
        if not args.world:
            sys.exit(f'{src.name} not found: give --world to ray-cast the frames from the true pose')
        frames, how = g.frames_by_raycast(g.read_rows(args.log), args.world), f'ray-cast from {args.world}'
    with open(d / 'frames.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'odom_x', 'odom_y', 'odom_yaw', 'points'])
        for t, (x, y, a), pts in frames:
            w.writerow([f'{t:.4f}', f'{x:.4f}', f'{y:.4f}', f'{a:.5f}', ';'.join(f'{px:.4f}:{py:.4f}' for px, py in pts)])
    n = sum(len(p) for _, _, p in frames)
    print(f'{len(frames)} frames, {n / max(1, len(frames)):.1f} points/frame, from {how} -> {d / "frames.csv"}')


def read_tum(path):
    out = []
    for line in Path(path).read_text().splitlines():
        v = line.split()
        if len(v) == 8 and not line.startswith('#'):
            t, x, y, _, qx, qy, qz, qw = map(float, v)
            out.append((t, x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    return out


def score(args):
    d, stem = mola_dir(args.log)
    tum = d / f'{args.tag}.tum'
    if not tum.exists() or not tum.read_text().strip():
        sys.exit(f'{tum} missing or empty: MOLA produced no trajectory (see {d / (args.tag + ".out")})')
    frames = g.frames_from_log(d / 'frames.csv')
    rows_all = g.read_rows(args.log)
    off = g.clock_offset([f[0] for f in frames], [f[1][:2] for f in frames], rows_all)
    poses = read_tum(tum)
    # MOLA starts at (0, 0, 0) on the first scan it processed (after --skip-first-n): anchor
    # its trajectory at that frame's odometry pose
    t0 = poses[0][0]
    ox, oy, oa = min(frames, key=lambda f: abs(f[0] - t0))[1]
    c, s = math.cos(oa), math.sin(oa)
    traj = [(t - off, ox + c * x - s * y, oy + s * x + c * y) for t, x, y, _ in poses]
    rows = [r for r in rows_all if r['phase'] not in ('takeoff', 'land')]
    ts = [float(r['t_s']) for r in rows]
    truth = [(float(r['true_x']), float(r['true_y'])) for r in rows]
    series = []
    if rows[0].get('odom_x') not in (None, '', 'nan'):
        series.append(('odometry (guide 4)', ts, [math.dist((float(r['odom_x']), float(r['odom_y'])), p)
                                                    for r, p in zip(rows, truth)]))
    series.append(('flown on', ts, [math.dist((float(r['x']), float(r['y'])), p) for r, p in zip(rows, truth)]))
    m = [(t, math.dist((x, y), g.interp(ts, truth, t))) for t, x, y in traj if ts[0] <= t <= ts[-1]]
    if not m:
        sys.exit('MOLA trajectory does not overlap the flight')
    series.append((f'MOLA LiDAR odometry ({args.tag})', [t for t, _ in m], [e for _, e in m]))
    rmse = lambda e: 100 * math.sqrt(sum(v * v for v in e) / len(e))  # noqa: E731
    print(f'{len(traj)} MOLA poses ({len(m)} in flight), clock offset {off:.2f} s')
    print(f'{"":36s} {"RMSE cm":>8s} {"max cm":>8s}')
    for name, _, e in series:
        print(f'{name:36s} {rmse(e):8.1f} {100 * max(e):8.1f}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 5.5), gridspec_kw={'width_ratios': [1, 1.4]})
    a1.plot(*zip(*truth), 'k-', lw=1.2, label='truth (Gazebo)')
    a1.plot([x for _, x, _ in traj], [y for _, _, y in traj], '--', color='tab:green', lw=1, label='MOLA')
    a1.set_aspect('equal')
    a1.legend(fontsize=8)
    a1.set_title('Top view')
    for (name, t, e), col in zip(series, ['tab:red', 'tab:blue', 'tab:green'][-len(series):]):
        a2.plot(t, [100 * v for v in e], color=col, lw=0.9, label=f'{name}: RMSE {rmse(e):.1f} cm')
    a2.set_xlabel('time (s)')
    a2.set_ylabel('horizontal error vs truth (cm)')
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8)
    a2.set_title('Position error')
    fig.suptitle(f'{stem}: MOLA LiDAR odometry on our ToF frames (offline)')
    fig.tight_layout()
    out = d / f'{args.tag}_compare.png'
    fig.savefig(out, dpi=110)
    print(f'Plot: {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('prepare')
    p.add_argument('log', type=Path)
    p.add_argument('--world', type=Path)
    s = sub.add_parser('score')
    s.add_argument('log', type=Path)
    s.add_argument('--tag', default='mola')
    args = ap.parse_args()
    {'prepare': prepare, 'score': score}[args.cmd](args)


if __name__ == '__main__':
    main()
