#!/usr/bin/env python3
"""Attitude error of a flight flown with --attitude ros2 (imu_filter_madgwick +
robot_localization on the noisy Gazebo IMU) against Gazebo's true attitude.

  python3 tools/plot_attitude.py logs/flight_waypoints_<time>.csv

Prints RMSE / max of the roll, pitch and yaw error and the final yaw drift, and plots the
errors against time (<log>_attitude.png).
"""
import argparse
import csv
import math
from pathlib import Path


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.log, newline='')))
    if not rows or 'att_yaw' not in rows[0]:
        raise SystemExit('no att_* columns: fly with --attitude ros2')
    rows = [r for r in rows if r['att_yaw'] != 'nan' and r['phase'] not in ('takeoff', 'land')]
    t = [float(r['t_s']) for r in rows]
    err = {k: [wrap(float(r['att_' + k]) - float(r['true_' + k])) for r in rows] for k in ('roll', 'pitch', 'yaw')}
    print(f'{len(rows)} samples, {t[-1] - t[0]:.0f} s')
    print(f'{"":6s} {"RMSE deg":>9s} {"max deg":>8s}')
    for k, e in err.items():
        print(f'{k:6s} {math.sqrt(sum(v * v for v in e) / len(e)):9.2f} {max(map(abs, e)):8.2f}')
    print(f'yaw drift over the flight: {err["yaw"][-1] - err["yaw"][0]:+.2f} deg '
          f'({(err["yaw"][-1] - err["yaw"][0]) / (t[-1] - t[0]):+.3f} deg/s)')
    ages = [float(r['att_age']) for r in rows if r['att_age'] != 'nan']
    if ages:
        print(f'estimate age: median {sorted(ages)[len(ages) // 2] * 1000:.0f} ms, max {max(ages) * 1000:.0f} ms')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig, axes = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    for ax, (k, e) in zip(axes, err.items()):
        ax.plot(t, e, lw=0.8)
        ax.axhline(0, color='k', lw=0.5)
        ax.set_ylabel(f'{k} error (deg)')
        ax.grid(alpha=0.3)
    axes[-1].set_xlabel('time (s)')
    fig.suptitle(f'{args.log.stem}: attitude error, ROS 2 (imu_filter_madgwick + robot_localization) vs truth')
    fig.tight_layout()
    out = args.log.with_name(args.log.stem + '_attitude.png')
    fig.savefig(out, dpi=110)
    print(f'Plot: {out}')


if __name__ == '__main__':
    main()
