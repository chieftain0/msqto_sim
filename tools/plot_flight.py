#!/usr/bin/env python3
"""Plot a flight log written by fly.py.

  python3 tools/plot_flight.py logs/flight_hover_20261026_101500.csv
  python3 tools/plot_flight.py logs/flight_navigate_....csv --world worlds/obstacle_course.sdf

Writes <csv>.png next to the log and prints a few numbers. Works over SSH (no window).
"""
import argparse
import csv
import math
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))


def read(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f'{path} has no data rows')
    cols = {k: [] for k in rows[0]}
    for row in rows:
        for k, v in row.items():
            cols[k].append(v if k == 'phase' else float(v))
    return cols


def phase_starts(phases):
    return [i for i in range(len(phases)) if i == 0 or phases[i] != phases[i - 1]]


def has_truth(d):
    """Logs from a noisy/estimated state source carry the real position as true_x/y/z."""
    return 'true_x' in d and any(abs(d['true_x'][i] - d['x'][i]) > 1e-4 for i in range(len(d['x'])))


def summary(d, world=None):
    z0 = d['z'][0]
    flying = [i for i, p in enumerate(d['phase']) if p not in ('takeoff', 'land')]
    xy_err = [math.hypot(d['sp_x'][i] - d['x'][i], d['sp_y'][i] - d['y'][i]) for i in flying]
    z_err = [abs(d['sp_z'][i] - d['z'][i]) for i in flying]
    print(f"duration {d['t_s'][-1]:.1f} s, max height {max(d['z']) - z0:.2f} m")
    print(f"max |roll| {max(map(abs, d['roll_deg'])):.1f} deg, max |pitch| {max(map(abs, d['pitch_deg'])):.1f} deg")
    if flying:
        rms = math.sqrt(sum(e * e for e in xy_err) / len(xy_err))
        print(f'tracking (excluding take-off/landing): horizontal RMS {rms * 100:.1f} cm, '
              f'max {max(xy_err) * 100:.1f} cm; vertical max {max(z_err) * 100:.1f} cm')
    if has_truth(d):
        est = [math.hypot(d['x'][i] - d['true_x'][i], d['y'][i] - d['true_y'][i]) for i in flying]
        rms = math.sqrt(sum(e * e for e in est) / len(est))
        true_err = [math.hypot(d['sp_x'][i] - d['true_x'][i], d['sp_y'][i] - d['true_y'][i]) for i in flying]
        print(f'estimate vs truth (horizontal): RMS {rms * 100:.1f} cm, max {max(est) * 100:.1f} cm; '
              f'true tracking max {max(true_err) * 100:.1f} cm')
    if world and flying:
        from msqto_sim.planner import load_obstacles
        obstacles = load_obstacles(world)
        px, py, pz = ('true_x', 'true_y', 'true_z') if 'true_x' in d else ('x', 'y', 'z')
        gap, at = min((min(o.distance((d[px][i], d[py][i], d[pz][i])) for o in obstacles), i) for i in flying)
        print(f'closest approach to an obstacle (drone centre, truth): {gap * 100:.1f} cm '
              f'at t={d["t_s"][at]:.1f} s; propeller tips reach 6.5 cm further')
    for name in [k for k in d if k.startswith('tof_')]:
        vals = [v for v in d[name] if not math.isnan(v) and not math.isinf(v)]
        if vals:
            print(f'{name}: closest {min(vals):.3f} m')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', type=Path)
    ap.add_argument('--world', type=Path, help='draw this world\'s obstacles under the top-down path')
    ap.add_argument('--show', action='store_true', help='also open a window (needs a desktop)')
    args = ap.parse_args()
    d = read(args.csv)
    summary(d, args.world)

    import matplotlib
    if not args.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t, z0 = d['t_s'], d['z'][0]
    fig, ax = plt.subplots(3, 2, figsize=(14, 11))

    a = ax[0, 0]
    if args.world:
        from msqto_sim.planner import OccupancyGrid, load_obstacles
        from matplotlib.colors import ListedColormap
        cruise = sorted(d['z'])[len(d['z']) * 3 // 4] - z0
        try:
            g = OccupancyGrid(load_obstacles(args.world), cruise, clearance=0.0)
            a.imshow(g.occ, origin='lower', interpolation='nearest', cmap=ListedColormap(['white', '#555555']),
                     vmin=0, vmax=1, extent=(g.x0, g.x0 + g.cols * g.res, g.y0, g.y0 + g.rows * g.res))
        except ValueError as e:
            print('[warn] no obstacles drawn:', e)
    a.plot(d['sp_x'], d['sp_y'], '--', label='setpoint')
    if has_truth(d):
        a.plot(d['x'], d['y'], label='drone (estimate)', alpha=0.6)
        a.plot(d['true_x'], d['true_y'], label='drone (truth)')
    else:
        a.plot(d['x'], d['y'], label='drone')
    a.set(xlabel='world x (m)', ylabel='world y (m)', title='Top view', aspect='equal')
    a.legend()

    a = ax[0, 1]
    a.plot(t, [z - z0 for z in d['sp_z']], '--', label='setpoint')
    a.plot(t, [z - z0 for z in d['z']], label='drone (truth)')
    if any(not math.isnan(v) for v in d.get('tof_down', [math.nan])):
        a.plot(t, d['tof_down'], ':', label='down ToF')
    a.set(ylabel='height above start (m)', title='Height')
    a.legend()

    a = ax[1, 0]
    a.plot(t, [math.hypot(d['sp_x'][i] - d['x'][i], d['sp_y'][i] - d['y'][i]) * 100 for i in range(len(t))],
           label='horizontal')
    a.plot(t, [(d['sp_z'][i] - d['z'][i]) * 100 for i in range(len(t))], label='vertical (sp - z)')
    if has_truth(d):
        a.plot(t, [math.hypot(d['x'][i] - d['true_x'][i], d['y'][i] - d['true_y'][i]) * 100
                   for i in range(len(t))], label='estimate - truth (horizontal)')
    a.set(ylabel='cm', title='Tracking error')
    a.legend()

    a = ax[1, 1]
    a.plot(t, d['roll_deg'], label='roll (truth)')
    a.plot(t, d['pitch_deg'], label='pitch (truth, + nose down)')
    a.plot(t, d['bf_roll'], ':', label='roll (Betaflight)')
    a.set(ylabel='deg', title='Attitude')
    a.legend(fontsize=8)

    a = ax[2, 0]
    for k in ('rc_thr', 'rc_roll', 'rc_pitch', 'rc_yaw'):
        a.plot(t, d[k], label=k)
    a.set(ylabel='us', title='RC sticks sent to Betaflight')
    a.legend(fontsize=8, ncol=4)

    a = ax[2, 1]
    plotted = False
    for k in [k for k in d if k.startswith('tof_')]:
        if any(not math.isnan(v) for v in d[k]):
            a.plot(t, [min(v, 4.0) for v in d[k]], label=k[4:])
            plotted = True
    a.set(ylabel='closest zone (m)', title='ToF sensors' if plotted else 'ToF sensors (not recorded)')
    if plotted:
        a.legend(fontsize=8, ncol=3)

    starts = phase_starts(d['phase'])
    for axis in ax.flat[1:]:
        axis.set_xlabel('time (s)')
        axis.grid(alpha=0.3)
        for i in starts[1:]:
            axis.axvline(t[i], color='grey', alpha=0.25, lw=0.7)
    for i in starts:
        ax[0, 1].text(t[i], 0.98, d['phase'][i], rotation=90, va='top', fontsize=6,
                      transform=ax[0, 1].get_xaxis_transform())
    ax[0, 0].grid(alpha=0.3)
    fig.suptitle(args.csv.name)
    fig.tight_layout()
    out = args.csv.with_suffix('.png')
    fig.savefig(out, dpi=130)
    print('Plot:', out)
    if args.show:
        plt.show()


if __name__ == '__main__':
    main()
