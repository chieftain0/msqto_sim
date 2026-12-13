#!/usr/bin/env python3
"""Run the ORIGINAL sparse-gslam (C++, ROS 1, in Docker: sparse_gslam_ros/) on one of our
flights, offline, and score it against Gazebo's ground truth.

  python3 tools/gslam_original.py prepare logs/flight_waypoints_<time>.csv [--world worlds/rooms.sdf]
  python3 tools/gslam_original.py score   logs/flight_waypoints_<time>.csv
  (sparse_gslam_ros/run_offline.sh does prepare + the Docker run + score in one go)

prepare  writes logs/gslam/<stem>/<stem>.log in the Carmen "FLASER" format, which the
         original's log_runner already reads (data_provider: carmen), so nothing inside
         the container is ours except the parameter file. One line per SLAM frame:
         time, odometry pose (x, y, yaw) and a ring of ranges. Our 4 horizontal sensors x
         4 zone columns sit at -172.5 + 15 k deg, so the ring holds them exactly (see
         sparse_gslam_ros/config/slam.yaml; empty beams are 99 m).
         The frames come from <log>_frames.csv (written by fly.py --estimator
         graphslam-original: exactly what SLAM was fed live). Older flights have none; for
         those the ToF zones are re-created by ray-casting --world from Gazebo's true pose
         (+1 cm noise, like Gazebo's sensor), 7.5 frames/s, with the flight's odometry.
score    reads the original's <stem>.result (corrected pose per frame), compares it with
         the truth, odometry, and (if it was flown) our Python SLAM, and plots the ERROR
         against time (logs/gslam/<stem>/<stem>_compare.png).
"""
import argparse
import bisect
import csv
import math
import os
import random
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

RING_STEP = 15.0            # deg between our zone columns
RING_MIN = -172.5           # deg, first beam (back sensor, left-most column)
RING_N = 24                 # beams in the ring = scan_size in config/slam.yaml
EMPTY = 99.0                # m, "no return" (beyond range_max, dropped by the original)
FRAME_HZ = 7.5              # frames per second, as fed to our SLAM


SLAM = os.environ.get('SLAM', 'original')     # the only option now (slam_image.sh)
NAME = 'ORIGINAL sparse-gslam'


def out_dir(csv_path):
    stem = Path(csv_path).stem
    return SIM / 'logs' / 'gslam' / stem, stem


def read_rows(csv_path):
    with open(csv_path, newline='') as f:
        return list(csv.DictReader(f))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


# ------------------------------------------------------------------ frames
def frames_from_log(path):
    """[(t, (odom x, y, yaw rad), [(x, y) body frame])] from <log>_frames.csv."""
    out = []
    for r in read_rows(path):
        pts = [tuple(map(float, p.split(':'))) for p in r['points'].split(';') if p]
        out.append((float(r['t']), (float(r['odom_x']), float(r['odom_y']), float(r['odom_yaw'])), pts))
    return out


def frames_by_raycast(rows, world, seed=1):
    """Re-create the SLAM frames of an older flight: ToF zones ray-cast from the true pose."""
    from msqto_sim import planner, tof_model
    from msqto_sim.frames import FrameExtractor
    obstacles = [o for o in planner.load_obstacles(world) if not o.name.startswith('ground/')]
    extractor = FrameExtractor(max_range=1.5)       # = GraphSlamSourceConfig.slam_max_range
    rng = random.Random(seed)
    lo, hi = tof_model.PARAMS['min_range_m'], tof_model.PARAMS['max_range_m']
    # True yaw: the odometry's yaw is the simulator's attitude plus the test gyro bias, if
    # any; take the bias out by a straight-line fit against Betaflight's (1-degree) yaw.
    use = [r for r in rows if r.get('odom_yaw') not in (None, '', 'nan')]
    t = [float(r['t_s']) for r in use]
    d = [wrap(float(r['odom_yaw']) - float(r['bf_yaw'])) for r in use]
    tm, dm = sum(t) / len(t), sum(d) / len(d)
    slope = sum((a - tm) * (b - dm) for a, b in zip(t, d)) / max(1e-9, sum((a - tm) ** 2 for a in t))
    out, next_t = [], -1.0
    for r in use:
        ts = float(r['t_s'])
        if ts < next_t:
            continue
        next_t = ts + 1.0 / FRAME_HZ
        yaw_true = float(r['odom_yaw']) - slope * (ts - t[0])
        roll, pitch = float(r['roll_deg']), float(r['pitch_deg'])
        pos = (float(r['true_x']), float(r['true_y']), float(r['true_z']))
        exact = tof_model.predict(obstacles, pos, roll, pitch, yaw_true, zones=True)
        zones = {}
        for name, ranges in exact.items():
            noisy = []
            for z in ranges:
                if math.isfinite(z):
                    z += rng.gauss(0.0, 0.01)
                    z = -math.inf if z < lo else (math.inf if z > hi else z)
                noisy.append(z)
            zones[name] = noisy
        pts = extractor.points(zones, roll, pitch)
        odom = (float(r['odom_x']), float(r['odom_y']), math.radians(float(r['odom_yaw'])))
        out.append((ts, odom, pts))
    return out


def ring(pts):
    """Body-frame points -> 47 ranges at 7.5 deg (every 2nd one is a zone column)."""
    full = [EMPTY] * (2 * RING_N - 1)
    for x, y in pts:
        k = round((math.degrees(math.atan2(y, x)) - RING_MIN) / RING_STEP) % RING_N
        r = math.hypot(x, y)
        full[2 * k] = min(full[2 * k], r)
    return full


def prepare(args):
    d, stem = out_dir(args.log)
    d.mkdir(parents=True, exist_ok=True)
    frames_csv = Path(str(args.log)[:-4] + '_frames.csv')
    if frames_csv.exists():
        frames, source = frames_from_log(frames_csv), f'{frames_csv.name} (as flown)'
    else:
        if not args.world:
            sys.exit(f'{frames_csv.name} not found (flight older than the frame log): give --world '
                     'to re-create the ToF frames by ray-casting from the true pose')
        frames, source = frames_by_raycast(read_rows(args.log), args.world), f'ray-cast from {args.world}'
    with open(d / f'{stem}.log', 'w') as f:
        for t, (x, y, th), pts in frames:
            r = ' '.join(f'{v:.4f}' for v in ring(pts))
            f.write(f'FLASER {2 * RING_N - 1} {r} {x:.5f} {y:.5f} {th:.6f} {x:.5f} {y:.5f} {th:.6f} '
                    f'{t:.4f} msqto {t:.4f}\n')
    n_pts = sum(len(p) for _, _, p in frames)
    print(f'{len(frames)} frames, {n_pts / max(1, len(frames)):.1f} points/frame, from {source}')
    print(f'Wrote {d / (stem + ".log")}')
    return d, stem


# ------------------------------------------------------------------ score
def read_result(d, stem, rows):
    """The original's corrected trajectory: [(t, x, y, yaw deg)] in our world frame."""
    res = d / f'{stem}.result'
    if not res.exists():
        sys.exit(f'{res} not found: run sparse_gslam_ros/run_offline.sh first')
    poses = []
    for line in res.read_text().splitlines():
        v = line.split()
        if len(v) >= 9 and v[0] == 'FLASER':
            poses.append((float(v[2]), float(v[3]), float(v[4]), float(v[8])))   # x, y, th, dt
    frames = [line.split() for line in (d / f'{stem}.log').read_text().splitlines()]
    t_frames = [float(v[-1]) for v in frames]
    first = frames[0]
    n = int(first[1])
    ox, oy, oth = (float(first[2 + n + 3 + i]) for i in range(3))
    # log_runner starts its trajectory at (0, 0, 0) on the first frame: put it back at the
    # first odometry pose. Its time column is the frame's own time stamp (write_result_odom
    # names it dt, but each odometry entry stores the frame's time).
    off = clock_offset(t_frames, [(float(v[2 + n + 3]), float(v[2 + n + 4])) for v in frames], rows)
    out = []
    c, s = math.cos(oth), math.sin(oth)
    for x, y, th, t in poses:
        out.append((t - off, ox + c * x - s * y, oy + s * x + c * y, math.degrees(oth + th)))
    return out


def interp(ts, vals, t):
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return vals[0]
    if i >= len(ts):
        return vals[-1]
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return tuple(p + a * (q - p) for p, q in zip(vals[i - 1], vals[i]))


def clock_offset(frame_ts, frame_xy, rows):
    """Seconds to SUBTRACT from frame times to get the flight CSV's t_s. Frames logged in
    flight (<log>_frames.csv) carry the simulator's clock, the CSV the flight's (in Gazebo
    they differ by however long Gazebo ran before take-off); ray-cast frames already use t_s
    (offset 0). Found by matching the odometry track that both files contain."""
    rows = [r for r in rows if r.get('odom_x') not in (None, '', 'nan')]
    if not rows:
        return 0.0
    ts = [float(r['t_s']) for r in rows]
    od = [(float(r['odom_x']), float(r['odom_y'])) for r in rows]
    moved = lambda xy: math.hypot(*xy) > 0.3  # noqa: E731
    try:
        g = next(t for t, p in zip(frame_ts, frame_xy) if moved(p)) - next(t for t, p in zip(ts, od) if moved(p))
    except StopIteration:
        return 0.0
    sample = list(zip(frame_ts, frame_xy))[::5]

    def cost(off):
        return sum(math.dist(p, interp(ts, od, t - off)) for t, p in sample) / len(sample)
    best = min((g + k * 0.01 for k in range(-150, 151)), key=cost)
    return best


def original_error(csv_path):
    """(RMSE, max) in cm of the original's last result for this flight, and the number of
    accepted loop closures in its console output (for tools/gslam_sweep.py)."""
    d, stem = out_dir(csv_path)
    rows = [r for r in read_rows(csv_path) if r['phase'] not in ('takeoff', 'land')]
    ts = [float(r['t_s']) for r in rows]
    truth = [(float(r['true_x']), float(r['true_y'])) for r in rows]
    e = [math.dist((x, y), interp(ts, truth, t)) for t, x, y, _ in read_result(d, stem, rows)
         if ts[0] <= t <= ts[-1]]
    out = (d / 'log_runner.out').read_text(errors='replace') if (d / 'log_runner.out').exists() else ''
    loops = out.count('match score:') - out.count('removing edge')
    return 100 * math.sqrt(sum(v * v for v in e) / len(e)), 100 * max(e), loops


def score(args):
    d, stem = out_dir(args.log)
    rows = [r for r in read_rows(args.log) if r['phase'] not in ('takeoff', 'land')]
    orig = read_result(d, stem, rows)
    ts = [float(r['t_s']) for r in rows]
    truth = [(float(r['true_x']), float(r['true_y'])) for r in rows]
    odom = [(float(r['odom_x']), float(r['odom_y'])) for r in rows] if rows[0].get('odom_x') else None
    ours = [(float(r['x']), float(r['y'])) for r in rows]
    t0, t1 = ts[0], ts[-1]
    o = [(t, x, y) for t, x, y, _ in orig if t0 <= t <= t1]

    def err_series(series):
        return [math.dist(p, q) for p, q in zip(series, truth)]

    e_orig = [(t, math.dist((x, y), interp(ts, truth, t))) for t, x, y in o]
    print(f'{len(orig)} corrected poses from the original ({len(o)} in flight)')
    print(f'{"":30s} {"RMSE cm":>8s} {"max cm":>8s}')
    rmse = lambda e: 100 * math.sqrt(sum(v * v for v in e) / len(e))  # noqa: E731
    lines = []
    if odom:
        e = err_series(odom)
        lines.append(('odometry (guide 4)', ts, e))
        print(f'{"odometry (guide 4)":30s} {rmse(e):8.1f} {100 * max(e):8.1f}')
    e = err_series(ours)
    lines.append(('flown on (estimator used in flight)', ts, e))
    print(f'{"flown on (estimator in flight)":30s} {rmse(e):8.1f} {100 * max(e):8.1f}')
    e = [v for _, v in e_orig]
    lines.append((f'{NAME} (offline)', [t for t, _ in e_orig], e))
    print(f'{NAME + " (C++)":30s} {rmse(e):8.1f} {100 * max(e):8.1f}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 5.5), gridspec_kw={'width_ratios': [1, 1.4]})
    a1.plot(*zip(*truth), 'k-', lw=1.2, label='truth (Gazebo)')
    if odom:
        a1.plot(*zip(*odom), '-', color='tab:red', lw=0.8, label='odometry')
    a1.plot([x for _, x, _ in o], [y for _, _, y in o], '--', color='tab:green', lw=1, label=NAME)
    a1.set_aspect('equal')
    a1.set_title('Top view')
    a1.legend(fontsize=8)
    colours = ['tab:red', 'tab:blue', 'tab:green']
    for (name, t, e), col in zip(lines, colours[-len(lines):]):
        a2.plot(t, [100 * v for v in e], color=col, lw=0.9, label=f'{name}: RMSE {rmse(e):.1f} cm')
    a2.set_xlabel('time (s)')
    a2.set_ylabel('horizontal error vs truth (cm)')
    a2.set_title('Position error')
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8)
    fig.suptitle(f'{stem}: {NAME} (C++, offline) vs what was flown')
    fig.tight_layout()
    out = d / f'{stem}_compare.png'
    fig.savefig(out, dpi=110)
    print(f'Plot: {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('prepare')
    p.add_argument('log', type=Path)
    p.add_argument('--world', type=Path, help='for flights without <log>_frames.csv')
    s = sub.add_parser('score')
    s.add_argument('log', type=Path)
    args = ap.parse_args()
    {'prepare': prepare, 'score': score}[args.cmd](args)


if __name__ == '__main__':
    main()
