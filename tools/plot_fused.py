#!/usr/bin/env python3
"""Step B: position error of a flight flown with --position ros2 against Gazebo's truth, for
  odometry (guide 4, what the original SLAM is fed),
  the original sparse-gslam's corrected pose (slam_x, slam_y), and
  robot_localization's map EKF that fuses it (what the drone flew on).

  python3 tools/plot_fused.py logs/flight_waypoints_<time>.csv

Prints RMSE / max of the horizontal error and how often the EKF was stale (fallback to the
SLAM pose), and plots the errors against time (<log>_fused.png).
"""
import argparse
import csv
import math
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.log, newline='')))
    if not rows or 'ekf_x' not in rows[0]:
        raise SystemExit('no ekf_* columns: fly with --estimator graphslam-original --attitude ros2 --position ros2')
    rows = [r for r in rows if r['phase'] not in ('takeoff', 'land')]
    t = [float(r['t_s']) for r in rows]

    def err(kx, ky):
        out = []
        for ti, r in zip(t, rows):
            if r[kx] not in ('', 'nan'):
                out.append((ti, math.hypot(float(r[kx]) - float(r['true_x']), float(r[ky]) - float(r['true_y']))))
        return out

    series = [('odometry (guide 4)', err('odom_x', 'odom_y'), 'tab:red'),
              ('original sparse-gslam', err('slam_x', 'slam_y'), 'tab:orange'),
              ('map EKF (robot_localization)', err('ekf_x', 'ekf_y'), 'tab:green'),
              ('flown on', err('x', 'y'), 'tab:blue')]
    rmse = lambda e: 100 * math.sqrt(sum(v * v for _, v in e) / len(e))  # noqa: E731
    print(f'{len(rows)} samples, {t[-1] - t[0]:.0f} s')
    print(f'{"":30s} {"RMSE cm":>8s} {"max cm":>8s}')
    for name, e, _ in series:
        if e:
            print(f'{name:30s} {rmse(e):8.1f} {100 * max(v for _, v in e):8.1f}')
    if rows[-1].get('slam_opt') not in (None, ''):
        loops = [(ti, int(r['slam_loops'])) for ti, r in zip(t, rows)]
        firsts = [ti for (ti, n), (_, p) in zip(loops[1:], loops) if n > p]
        print(f"original sparse-gslam: {rows[-1]['slam_kf']} keyframes, {loops[-1][1]} loop closures"
              + (f" (at {', '.join(f'{x:.0f}' for x in firsts)} s)" if firsts else '')
              + f", pose graph optimised up to keyframe {rows[-1]['slam_opt']}")
    yerr = [(float(r['yaw_deg']) - float(r['true_yaw']) + 180) % 360 - 180 for r in rows]
    print(f'heading flown on: error RMS {math.sqrt(sum(e * e for e in yerr) / len(yerr)):.2f} deg, '
          f'max {max(map(abs, yerr)):.2f} deg, at the end {yerr[-1]:+.2f} deg')
    if rows[-1].get('wall_n') not in (None, '', '0'):
        print(f"wall headings sent to the map EKF: {rows[-1]['wall_n']}")
    fb = int(rows[-1]['ekf_fallback'])
    print(f'EKF stale (flown on the SLAM pose instead): {fb} control steps')
    ages = sorted(float(r['ekf_age']) for r in rows if r['ekf_age'] not in ('', 'nan'))
    if ages:
        print(f'EKF output age: median {ages[len(ages) // 2] * 1000:.0f} ms, max {ages[-1] * 1000:.0f} ms')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig, ax = plt.subplots(figsize=(11, 5))
    for name, e, col in series[:3]:
        if e:
            ax.plot([a for a, _ in e], [100 * v for _, v in e], color=col, lw=0.9,
                    label=f'{name}: RMSE {rmse(e):.1f} cm')
    ax.set_xlabel('time (s)')
    ax.set_ylabel('horizontal error vs truth (cm)')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title(f'{args.log.stem}: position error, step B (robot_localization fusing the original sparse-gslam)')
    fig.tight_layout()
    out = args.log.with_name(args.log.stem + '_fused.png')
    fig.savefig(out, dpi=110)
    print(f'Plot: {out}')


if __name__ == '__main__':
    main()
