#!/usr/bin/env python3
"""Tune the ORIGINAL sparse-gslam's parameters (sparse_gslam_ros/config/slam.yaml) on
several recorded flights at once, offline (Linux, Docker image built):

  python3 tools/gslam_sweep.py                       # the flights and variants below
  python3 tools/gslam_sweep.py --only base std_w3  # some variants only
  python3 tools/gslam_sweep.py --round 1             # an earlier round

Each variant = the base config with a few values changed. For every variant and flight it
runs sparse_gslam_ros/run_offline.sh (the original's log_runner, unchanged) and reads the
error against Gazebo's truth. Prints one table (RMSE / max in cm, accepted loop closures)
and writes it to logs/gslam/sweep.txt. Only parameters change, never the original's code.
"""
import argparse
import os
import subprocess
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM / 'tools'))
import gslam_original  # noqa: E402

BASE_CONFIG = 'sparse_gslam_ros/config/slam.yaml'
OUT = gslam_original.out_dir('x.csv')[0].parent

# Gazebo flights: (log, world). Two with 0.1 deg/s gyro drift, one without.
FLIGHTS = [
    ('logs/flight_waypoints_20261201_111559.csv', 'worlds/rooms.sdf'),   # rooms, drift
    ('logs/flight_waypoints_20261130_221109.csv', 'worlds/loop.sdf'),    # loop, drift
    ('logs/flight_waypoints_20261201_110830.csv', 'worlds/rooms.sdf'),   # rooms, no drift
]

# Round 1 (loop closure; base had loop_closure_min_score 0.7). Result, mean RMSE: base 9.8,
# score0.6 9.2 (adopted), others 9.6-10.6. The loop flight never closed a loop (8.9 cm in
# every variant): there, all the correction comes from the front end -> round 2.
ROUND1 = {
    'base': {},
    'score0.6': {'loop_closure_min_score': 0.6},
    'score0.55': {'loop_closure_min_score': 0.55},
    'traj5': {'last_traj_length': 5.0},
    'submap6': {'submap_trajectory_length': 6.0},
    'orig_lengths': {'last_traj_length': 5.0, 'submap_trajectory_length': 6.0},
    'not_match2': {'last_submap_not_match': 2},
    'every7': {'match_interval': 7},
    'wide': {'linear_search_window': 2.0, 'angular_search_window': 0.5},
    'score0.6_traj5_every7': {'loop_closure_min_score': 0.6, 'last_traj_length': 5.0, 'match_interval': 7},
}

# Round 2 (front end: the landmark graph of wall lines; base = config with score 0.6).
# std_x / std_y / std_w: odometry noise per step (forward, sideways, heading), i.e. how much
# the wall lines may pull the trajectory; std_r: range noise; landmark_assoc_thresh: how
# readily a segment joins a known line; multicloud_size: points per multiscan (24 per frame).
ROUND2 = {
    'base': {},
    'std_w0.3': {'std_w': 0.3},
    'std_w3': {'std_w': 3.0},
    'std_y0.3': {'std_y': 0.3},
    'std_xy0.1': {'std_x': 0.1, 'std_y': 0.1},
    'std_r0.02': {'std_r': 0.02},
    'std_r0.15': {'std_r': 0.15},
    'assoc0.3': {'landmark_assoc_thresh': 0.3},
    'assoc0.8': {'landmark_assoc_thresh': 0.8},
    'mc240': {'multicloud_size': 240},
    'mc600': {'multicloud_size': 600},
}

# Round 3 swept SoMaSLAM's Manhattan parameters (4 Dec flights): no variant beat the original
# (mean 50-52 cm vs 35.8 cm). Its variants: archive/somaslam/README.md.

# Round 4 (odometry std values on the 5 Dec flights): smaller std_x / std_y / std_w make the
# odometry edges stiffer, so the coarse wall lines pull the trajectory less between loop
# closures. Compare 'base' on 104157 (no drift) with guide 4 alone there: 2.9 cm.
ROUND4 = {
    'base': {},
    'std_x0.1': {'std_x': 0.1},
    'std_x0.05': {'std_x': 0.05},
    'std_y0.3': {'std_y': 0.3},
    'std_y0.1': {'std_y': 0.1},
    'std_w0.3': {'std_w': 0.3},
    'std_w0.1': {'std_w': 0.1},
    'all0.3': {'std_x': 0.1, 'std_y': 0.3, 'std_w': 0.3},
    'all0.1': {'std_x': 0.1, 'std_y': 0.1, 'std_w': 0.1},
    'all0.05': {'std_x': 0.05, 'std_y': 0.05, 'std_w': 0.05},
}
# Round 4 result (mean RMSE over the three flights, cm): base 15.8; std_x0.05 14.8 (no-drift
# flight 6.5 -> 3.1); std_y0.3 14.6; any lower std_w much worse (21-28: the gyro-bias drift
# needs SLAM free to turn the heading). Round 5 combines the two that helped, std_w kept at 1.0.
ROUND5 = {
    'base': {},
    'x0.05_y0.3': {'std_x': 0.05, 'std_y': 0.3},
    'x0.05_y0.5': {'std_x': 0.05, 'std_y': 0.5},
    'x0.1_y0.3': {'std_x': 0.1, 'std_y': 0.3},
    'x0.02_y0.3': {'std_x': 0.02, 'std_y': 0.3},
}
FLIGHTS_DEC5 = [
    ('logs/flight_waypoints_20261205_104157.csv', 'worlds/rooms.sdf'),   # no drift
    ('logs/flight_waypoints_20261205_104539.csv', 'worlds/rooms.sdf'),   # drift
    ('logs/flight_waypoints_20261205_102918.csv', 'worlds/rooms.sdf'),   # drift
]

ROUNDS = {1: ROUND1, 2: ROUND2, 4: ROUND4, 5: ROUND5}
ROUND_FLIGHTS = {4: FLIGHTS_DEC5, 5: FLIGHTS_DEC5}
# Round 5 result: all within 14.2-16.1 cm mean (base 15.8), no better than std_x0.05 alone,
# which is now in slam.yaml (no-drift flight 3.1 cm). Drift flights stay ~18-25 cm whatever
# the std values: set by the distance between loop closures, not by these.
VARIANTS = ROUND5


def write_config(name, changes):
    base = (SIM / BASE_CONFIG).read_text().splitlines()
    out = []
    for line in base:
        key = line.split(':', 1)[0].strip()
        if key in changes and not line.lstrip().startswith('#'):
            line = f'{key}: {changes[key]}    # sweep: {name}'
        out.append(line)
    rel = OUT.relative_to(SIM) / 'sweep' / f'{name}.yaml'
    (SIM / rel).parent.mkdir(parents=True, exist_ok=True)
    (SIM / rel).write_text('\n'.join(out) + '\n')
    return rel


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', nargs='*', help='variant names (default: all)')
    ap.add_argument('--round', type=int, default=max(ROUNDS), help='which set of variants (default: latest)')
    args = ap.parse_args()
    variants = ROUNDS[args.round]
    names = args.only or list(variants)
    flights = [(log, world) for log, world in ROUND_FLIGHTS.get(args.round, FLIGHTS) if (SIM / log).exists()]
    if not flights:
        sys.exit('none of the sweep flights are in logs/')
    head = f'{"variant":24s}' + ''.join(f' {Path(log).stem[-15:]:>24s}' for log, _ in flights) + f' {"mean RMSE":>10s}'
    lines = [head, f'{"":24s}' + ''.join(f' {"RMSE / max cm, loops":>24s}' for _ in flights)]
    print(lines[0], flush=True)
    for name in names:
        cfg = write_config(name, variants[name])
        cells, rmses = [], []
        for log, world in flights:
            env = dict(os.environ, SLAM_CONFIG=str(cfg), SKIP_PREPARE='1', NO_SCORE='1')
            r = subprocess.run(['bash', 'sparse_gslam_ros/run_offline.sh', log, '--world', world],
                               cwd=SIM, env=env, capture_output=True, text=True)
            if r.returncode != 0:
                cells.append(f'{"failed":>24s}')
                print(r.stdout[-1500:], r.stderr[-1500:], file=sys.stderr)
                continue
            rmse, worst, loops = gslam_original.original_error(SIM / log)
            rmses.append(rmse)
            cells.append(f' {rmse:7.1f} / {worst:6.1f}, {loops:3d}'.rjust(24))
        mean = sum(rmses) / len(rmses) if rmses else float('nan')
        line = f'{name:24s}' + ''.join(f' {c}' for c in cells) + f' {mean:10.1f}'
        lines.append(line)
        print(line, flush=True)
    (OUT / 'sweep.txt').write_text('\n'.join(lines) + '\n')
    print(f'\nTable: {OUT.relative_to(SIM)}/sweep.txt. Variants are in tools/gslam_sweep.py; their configs in {OUT.relative_to(SIM)}/sweep/.')


if __name__ == '__main__':
    main()
