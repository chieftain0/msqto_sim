#!/usr/bin/env python3
"""Waypoint-mission accuracy from a flight log: Euclidean (3-D) position errors.

  python3 tools/waypoint_error.py logs/flight_waypoints_<time>.csv missions/helix.csv --z-offset 0.3
  python3 tools/waypoint_error.py LOG missions/square.json --table errors.csv

Give the same mission file and --z-offset you flew with. Uses the true position
(true_x/y/z) when the log has it, so --noisy runs are judged by where the drone really
went. Reports:

  closest approach   for each waypoint, the smallest 3-D distance between the drone and
                     the waypoint during the flight. The fair measure for --smooth runs,
                     where the drone passes waypoints without stopping.
  end-of-leg error   3-D distance at the moment the drone moved on to the next waypoint
                     (last log row of that waypoint's phase). For stop-at-each-waypoint
                     runs this is the arrival error after the hold.
  path deviation     at every log row, the 3-D distance from the drone to the nearest
                     point of the straight-line path through the waypoints.
  heading            while moving (> 0.1 m/s): the angle between the nose and the direction
                     of travel (about 0 deg for --yaw-mode face, anything for 'fixed'),
                     and between the nose and the heading setpoint (how well yaw tracks).
"""
import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))


def read_log(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f'{path} has no data rows')
    return rows


def positions(rows):
    """[(t, phase, (x, y, height above the start))] using the true position if logged."""
    keys = ('true_x', 'true_y', 'true_z') if 'true_x' in rows[0] else ('x', 'y', 'z')
    z0 = float(rows[0][keys[2]])
    return [(float(r['t_s']), r['phase'], (float(r[keys[0]]), float(r[keys[1]]), float(r[keys[2]]) - z0))
            for r in rows]


def mission_waypoints(rows, mission, z_offset=0.0):
    """World (x, y, height) waypoints as fly.py flew them."""
    sys.argv = sys.argv[:1]
    import fly
    frame, wps, _ = fly.load_waypoints(mission)
    x0, y0 = (float(rows[0]['x']), float(rows[0]['y'])) if frame == 'start' else (0.0, 0.0)
    return [(x0 + x, y0 + y, h + z_offset) for x, y, h in wps]


def point_segment(p, a, b):
    ab = [b[k] - a[k] for k in range(3)]
    n = sum(v * v for v in ab)
    u = 0.0 if n == 0 else max(0.0, min(1.0, sum((p[k] - a[k]) * ab[k] for k in range(3)) / n))
    return math.dist(p, [a[k] + u * ab[k] for k in range(3)])


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def travel_heading(rows, min_speed=0.1):
    """(t, direction of travel in deg, nose heading in deg, heading setpoint or None) for
    each mission row where the drone moves faster than min_speed."""
    out = []
    for r in rows:
        if not r['phase'].startswith('waypoint'):
            continue
        vx, vy = float(r['vx']), float(r['vy'])
        if math.hypot(vx, vy) > min_speed:
            sp = float(r['yaw_sp']) if r.get('yaw_sp') else None
            out.append((float(r['t_s']), math.degrees(math.atan2(vy, vx)), float(r['yaw_deg']), sp))
    return out


def analyse(rows, wps):
    pos = positions(rows)
    mission = [(t, ph, p) for t, ph, p in pos if ph.startswith('waypoint')]
    if not mission:
        raise SystemExit('no "waypoint i/N" phases in this log')
    closest = [min(math.dist(p, w) for _, _, p in mission) for w in wps]
    last_row = {}
    for t, ph, p in mission:
        last_row[int(ph.split()[1].split('/')[0])] = p
    end = [math.dist(last_row[i + 1], w) if i + 1 in last_row else math.nan for i, w in enumerate(wps)]
    legs = list(zip(wps, wps[1:])) or [(wps[0], wps[0])]
    first = next(i for i, (_, ph, _) in enumerate(mission) if not ph.startswith('waypoint 1/'))  \
        if any(not ph.startswith('waypoint 1/') for _, ph, _ in mission) else 0
    deviation = [(t, min(point_segment(p, a, b) for a, b in legs)) for t, _, p in mission[first:]]
    speed = []
    for (t0, _, p0), (t1, _, p1) in zip(mission, mission[1:]):
        if t1 > t0:
            speed.append(math.dist(p0, p1) / (t1 - t0))
    heading = travel_heading(rows)
    return {'closest': closest, 'end': end, 'deviation': deviation, 'speed': speed,
            'duration': mission[-1][0] - mission[0][0],
            'nose_vs_travel': [abs(wrap(y - tr)) for _, tr, y, _ in heading],
            'nose_vs_setpoint': [abs(wrap(y - sp)) for _, _, y, sp in heading if sp is not None]}


def summary(res):
    c, e, d = res['closest'], [v for v in res['end'] if not math.isnan(v)], [v for _, v in res['deviation']]
    lines = [f"mission time {res['duration']:.1f} s, mean speed {statistics.mean(res['speed']):.2f} m/s "
             f"(min {min(res['speed']):.2f}, max {max(res['speed']):.2f})",
             f'closest approach to each waypoint (3-D): mean {statistics.mean(c) * 100:.1f} cm, '
             f'max {max(c) * 100:.1f} cm (waypoint {c.index(max(c)) + 1})',
             f'end-of-leg error (3-D):                  mean {statistics.mean(e) * 100:.1f} cm, '
             f'max {max(e) * 100:.1f} cm']
    if d:
        rms = math.sqrt(sum(v * v for v in d) / len(d))
        lines.append(f'deviation from the straight-line path:  RMS {rms * 100:.1f} cm, max {max(d) * 100:.1f} cm '
                     '(after reaching waypoint 1)')
    for key, what in (('nose_vs_travel', 'nose vs direction of travel'), ('nose_vs_setpoint', 'nose vs heading setpoint')):
        h = sorted(res.get(key) or [])
        if h:
            lines.append(f'{what + ":":40s} mean {statistics.mean(h):.1f} deg, '
                         f'95% within {h[int(0.95 * (len(h) - 1))]:.1f} deg, max {h[-1]:.1f} deg (while moving)')
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('mission', type=Path, help='the waypoint file that was flown (.json or .csv)')
    ap.add_argument('--z-offset', type=float, default=0.0, help='the --z-offset used in flight')
    ap.add_argument('--table', type=Path, help='also write a per-waypoint CSV table here')
    args = ap.parse_args()
    rows = read_log(args.log)
    wps = mission_waypoints(rows, args.mission, args.z_offset)
    res = analyse(rows, wps)
    print(summary(res))
    if args.table:
        with open(args.table, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['waypoint', 'x', 'y', 'h', 'closest_m', 'end_of_leg_m'])
            for i, (p, c, e) in enumerate(zip(wps, res['closest'], res['end']), 1):
                w.writerow([i, f'{p[0]:.3f}', f'{p[1]:.3f}', f'{p[2]:.3f}', f'{c:.4f}', f'{e:.4f}'])
        print('Table:', args.table)


if __name__ == '__main__':
    main()
