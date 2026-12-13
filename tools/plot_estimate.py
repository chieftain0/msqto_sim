#!/usr/bin/env python3
"""How good was the ToF-only position estimate? (flights with --estimator tof)

  python3 tools/plot_estimate.py logs/flight_waypoints_<time>.csv

Prints, per axis, the error of the estimate against Gazebo's truth (RMS, max) and how
often the truth was inside the filter's own +-2 sigma, then writes <log>_estimate.png:

  x, y, height    estimate vs truth over time
  error           estimate - truth per axis, with the filter's +-2 sigma band: the band
                  should contain the error ~95 % of the time. Error outside a narrow
                  band = the filter is overconfident (a wrong wall); a wide band = no
                  wall in range on that axis, the filter is coasting on the motion model
  walls           how many walls the filter used each step, and rejected measurements
  top view        estimated vs true path
"""
import argparse
import csv
import math
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('--show', action='store_true', help='also open a window (needs a desktop)')
    args = ap.parse_args()
    with open(args.log, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows or 'est_std_x' not in rows[0]:
        raise SystemExit('this log has no estimator columns: fly with --estimator tof')
    rows = [r for r in rows if r['est_std_x'] != 'nan']
    t = [float(r['t_s']) for r in rows]
    flying = [i for i, r in enumerate(rows) if r['phase'] not in ('takeoff', 'land')]

    print(f'{"axis":6s} {"RMS cm":>7s} {"max cm":>7s} {"inside 2 sigma":>15s}   (excluding take-off/landing)')
    est, true, err, std = {}, {}, {}, {}
    for k in 'xyz':
        est[k] = [float(r[k]) for r in rows]
        true[k] = [float(r['true_' + k]) for r in rows]
        err[k] = [e - g for e, g in zip(est[k], true[k])]
        std[k] = [float(r['est_std_' + k]) for r in rows]
        e = [err[k][i] for i in flying]
        inside = sum(abs(err[k][i]) <= 2 * std[k][i] for i in flying) / len(flying)
        print(f'{k:6s} {math.sqrt(sum(v * v for v in e) / len(e)) * 100:7.1f} {max(map(abs, e)) * 100:7.1f} '
              f'{inside * 100:14.0f}%')

    import matplotlib
    if not args.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 2, figsize=(14, 11))
    for a, k, label in zip(ax[:, 0], 'xyz', ('x (m)', 'y (m)', 'height (m, base_link)')):
        a.plot(t, true[k], lw=1.0, label='truth (Gazebo)')
        a.plot(t, est[k], '--', lw=1.0, label='ToF estimate')
        a.set(ylabel=label, xlabel='time (s)')
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    ax[0, 0].set_title('Estimate vs truth')

    a = ax[0, 1]
    for k, c in zip('xyz', ('C0', 'C1', 'C2')):
        a.plot(t, [v * 100 for v in err[k]], color=c, lw=0.8, label=f'{k} error')
        a.fill_between(t, [-200 * s for s in std[k]], [200 * s for s in std[k]], color=c, alpha=0.12)
    a.set(ylabel='cm', xlabel='time (s)', title='Estimate - truth, with the filter\'s +-2 sigma (shaded)')
    a.grid(alpha=0.3)
    a.legend(fontsize=8)

    a = ax[1, 1]
    a.plot(t, [int(r['est_walls']) for r in rows], lw=0.8, label='walls used')
    rej = [(ti, int(r['est_rejected'])) for ti, r in zip(t, rows) if int(r['est_rejected'])]
    a.plot([v[0] for v in rej], [v[1] for v in rej], 'x', ms=4, color='C3',
           label=f'measurements rejected ({len(rej)} steps)')
    a.set(xlabel='time (s)', title='Walls in view')
    a.grid(alpha=0.3)
    a.legend(fontsize=8)

    a = ax[2, 1]
    a.plot(true['x'], true['y'], lw=1.0, label='truth')
    a.plot(est['x'], est['y'], '--', lw=1.0, label='estimate')
    a.plot([float(r['sp_x']) for r in rows], [float(r['sp_y']) for r in rows], ':', lw=0.8, label='setpoint')
    a.set(xlabel='x (m)', ylabel='y (m)', title='Top view')
    a.set_aspect('equal', adjustable='datalim')
    a.grid(alpha=0.3)
    a.legend(fontsize=8)

    fig.suptitle(f'{args.log.name}: position from ToF + attitude only')
    fig.tight_layout()
    out = args.log.with_name(args.log.stem + '_estimate.png')
    fig.savefig(out, dpi=110)
    print('Plot:', out)
    if args.show:
        plt.show()


if __name__ == '__main__':
    main()
