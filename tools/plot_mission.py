#!/usr/bin/env python3
"""Report figure for a waypoint mission: path, Euclidean error, and the control cascade.

  python3 tools/plot_mission.py logs/flight_waypoints_<time>.csv missions/helix.csv --z-offset 0.3

Writes <log>_mission.png next to the log (and prints tools/waypoint_error.py's numbers):

  3-D path        flown path (truth) and the waypoints
  top view        same, seen from above
  position error  Euclidean distance to the active target (err_3d) and the deviation
                  from the straight-line path between waypoints
  speed           horizontal speed: smooth runs stay near cruise, stop-and-go runs pulse
  velocity loop   commanded vs actual velocity (x and y)
  attitude        commanded vs actual roll and pitch (Gazebo truth), and Betaflight's own
                  estimate: how well Betaflight's ANGLE mode holds the tilt it is asked for
  heading         heading setpoint vs actual heading (yaw), and the direction of travel:
                  with --yaw-mode face all three lie on top of each other

The velocity/attitude/heading panels need a log from this version of fly.py (columns
cmd_vx ... yaw_sp); older logs get the first four panels only.
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import waypoint_error as we  # noqa: E402


def unwrap(deg):
    """Remove the +-180 deg jumps so a steady turn plots as a straight line."""
    out = [deg[0]]
    for v in deg[1:]:
        out.append(out[-1] + (v - out[-1] + 180.0) % 360.0 - 180.0)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('mission', type=Path, help='the waypoint file that was flown (.json or .csv)')
    ap.add_argument('--z-offset', type=float, default=0.0, help='the --z-offset used in flight')
    ap.add_argument('--show', action='store_true', help='also open a window (needs a desktop)')
    args = ap.parse_args()

    rows = we.read_log(args.log)
    wps = we.mission_waypoints(rows, args.mission, args.z_offset)
    res = we.analyse(rows, wps)
    print(we.summary(res))

    import matplotlib
    if not args.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    col = lambda k: [float(r[k]) for r in rows]   # noqa: E731
    pos = we.positions(rows)
    t = [p[0] for p in pos]
    xs, ys, hs = ([p[2][k] for p in pos] for k in range(3))
    wx, wy, wh = zip(*wps)
    cascade = 'cmd_vx' in rows[0]

    fig = plt.figure(figsize=(15, 16 if cascade else 10))
    nrow = 4 if cascade else 2
    ax3 = fig.add_subplot(nrow, 2, 1, projection='3d')
    ax3.plot(xs, ys, hs, lw=1.2, label='drone (truth)')
    ax3.plot(wx, wy, wh, 'o', ms=3, color='C3', label='waypoints')
    ax3.set(xlabel='x (m)', ylabel='y (m)', zlabel='height (m)', title='3-D path')
    ax3.legend(fontsize=8)

    a = fig.add_subplot(nrow, 2, 2)
    a.plot(wx, wy, '--', color='C3', lw=0.8, alpha=0.6)
    a.plot(wx, wy, 'o', ms=3, color='C3', label='waypoints')
    a.plot(xs, ys, lw=1.0, label='drone (truth)')
    a.set(xlabel='x (m)', ylabel='y (m)', title='Top view', aspect='equal')
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    a = fig.add_subplot(nrow, 2, 3)
    if 'err_3d' in rows[0]:
        a.plot(t, [v * 100 for v in col('err_3d')], lw=0.8, label='distance to active target (err_3d)')
    a.plot([p[0] for p in res['deviation']], [v * 100 for _, v in res['deviation']], lw=0.8,
           label='deviation from waypoint path')
    a.set(xlabel='time (s)', ylabel='cm', title='Position error (Euclidean, 3-D)')
    a.legend(fontsize=8)
    a.grid(alpha=0.3)

    a = fig.add_subplot(nrow, 2, 4)
    a.plot(t, [math.hypot(vx, vy) for vx, vy in zip(col('vx'), col('vy'))], lw=0.8)
    a.set(xlabel='time (s)', ylabel='m/s', title='Horizontal speed')
    a.grid(alpha=0.3)

    if cascade:
        a = fig.add_subplot(nrow, 2, 5)
        for k, c in (('x', 'C0'), ('y', 'C1')):
            a.plot(t, col('cmd_v' + k), '--', color=c, lw=0.8, label=f'v{k} command')
            a.plot(t, col('v' + k), color=c, lw=0.8, label=f'v{k} actual')
        a.set(xlabel='time (s)', ylabel='m/s', title='Velocity loop: command vs actual')
        a.legend(fontsize=8, ncol=2)
        a.grid(alpha=0.3)

        a = fig.add_subplot(nrow, 2, 6)
        for k, c in (('roll', 'C0'), ('pitch', 'C1')):
            a.plot(t, col('cmd_' + k), '--', color=c, lw=0.8, label=f'{k} command')
            a.plot(t, col(k + '_deg'), color=c, lw=0.8, label=f'{k} actual')
            a.plot(t, col('bf_' + k), ':', color=c, lw=0.8, label=f'{k} Betaflight')
        a.set(xlabel='time (s)', ylabel='deg', title='Attitude: command vs actual')
        a.legend(fontsize=7, ncol=3)
        a.grid(alpha=0.3)

        a = fig.add_subplot(nrow, 2, 7)
        a.plot(t, unwrap(col('yaw_sp')), '--', lw=0.8, label='heading setpoint')
        a.plot(t, unwrap(col('yaw_deg')), lw=0.8, label='heading')
        trav = we.travel_heading(rows)
        if trav:
            # Direction of travel, shifted by whole turns to sit next to the heading curve.
            yaw_u = dict(zip(t, unwrap(col('yaw_deg'))))
            tt = [p[0] for p in trav]
            dirs = [yaw_u.get(ti, y) + we.wrap(tr - y) for ti, tr, y, _ in trav]
            a.plot(tt, dirs, '.', ms=1.5, color='C2', label='direction of travel (> 0.1 m/s)')
        a.set(xlabel='time (s)', ylabel='deg', title='Heading (yaw)')
        a.legend(fontsize=8)
        a.grid(alpha=0.3)

        a = fig.add_subplot(nrow, 2, 8)
        a.plot(range(1, len(wps) + 1), [v * 100 for v in res['closest']], '.-', lw=0.8, label='closest approach')
        a.plot(range(1, len(wps) + 1), [v * 100 for v in res['end']], '.', ms=3, label='end of leg')
        a.set(xlabel='waypoint', ylabel='cm', title='Error per waypoint (3-D)')
        a.legend(fontsize=8)
        a.grid(alpha=0.3)

    fig.suptitle(f'{args.log.name}  ({args.mission.name})')
    fig.tight_layout()
    out = args.log.with_name(args.log.stem + '_mission.png')
    fig.savefig(out, dpi=120)
    print('Plot:', out)
    if args.show:
        plt.show()


if __name__ == '__main__':
    main()
