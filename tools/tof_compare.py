#!/usr/bin/env python3
"""Compare the ToF readings in a flight log with ray-traced predictions from the map.

  python3 tools/tof_compare.py logs/flight_navigate_<time>.csv --world worlds/obstacle_course.sdf
  python3 tools/tof_compare.py LOG --world WORLD --plot          # also <log>_tof.png

For every logged ToF reading, msqto_sim.tof_model.predict() casts the sensor's rays
from the drone's TRUE pose against the world's boxes/cylinders and the floor, and the
result is compared with what Gazebo's sensor reported. Expect differences of about the
sensor noise (1 cm) plus timing: ToF updates at 30 Hz, so a reading can be up to
~33 ms old (1 cm at 0.3 m/s). A sensor that is consistently off means a wrong
mounting pose, frame or world geometry. This same prediction is what a map-based
position estimator would compare against.

Needs a log with ToF data (a world with the Sensors system, e.g. obstacle_course, and
--tof, the default for navigate).
"""
import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

from msqto_sim import planner, tof_model  # noqa: E402
from msqto_sim.tof import DIRECTIONS  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log', type=Path)
    ap.add_argument('--world', type=Path, required=True, help='the world that was flown')
    ap.add_argument('--every', type=int, default=5, help='use every Nth log row (default 5 = 10 Hz)')
    ap.add_argument('--plot', action='store_true', help='write <log>_tof.png')
    args = ap.parse_args()

    with open(args.log, newline='') as f:
        rows = list(csv.DictReader(f))[::args.every]
    obstacles = planner.load_obstacles(args.world)
    keys = ('true_x', 'true_y', 'true_z') if 'true_x' in rows[0] else ('x', 'y', 'z')
    t, meas, pred = [], {n: [] for n in DIRECTIONS}, {n: [] for n in DIRECTIONS}
    for r in rows:
        if all(math.isnan(float(r[f'tof_{n}'])) for n in DIRECTIONS):
            continue
        p = tof_model.predict(obstacles, [float(r[k]) for k in keys],
                              float(r['roll_deg']), float(r['pitch_deg']), float(r['yaw_deg']))
        t.append(float(r['t_s']))
        for n in DIRECTIONS:
            meas[n].append(float(r[f'tof_{n}']))
            pred[n].append(p[n])
    if not t:
        raise SystemExit('no ToF readings in this log (fly a world with sensors, with --tof)')

    print(f'{len(t)} samples; measured - predicted, where both are within range:')
    print(f'{"sensor":7s} {"pairs":>6s} {"bias cm":>8s} {"RMS cm":>7s} {"max cm":>7s}  range-status agreement')
    for n in DIRECTIONS:
        both = [(m, q) for m, q in zip(meas[n], pred[n]) if math.isfinite(m) and math.isfinite(q) and m > 0 and q > 0]
        agree = sum((math.isfinite(m) and m > 0) == (math.isfinite(q) and q > 0)
                    for m, q in zip(meas[n], pred[n]) if not math.isnan(m))
        valid = sum(not math.isnan(m) for m in meas[n])
        if both:
            e = [(m - q) * 100 for m, q in both]
            rms = math.sqrt(sum(x * x for x in e) / len(e))
            print(f'{n:7s} {len(both):6d} {statistics.mean(e):+8.1f} {rms:7.1f} {max(map(abs, e)):7.1f}  '
                  f'{agree}/{valid}')
        else:
            print(f'{n:7s} {0:6d} {"-":>8s} {"-":>7s} {"-":>7s}  {agree}/{valid}')

    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 2, figsize=(14, 10), sharex=True)
        for a, n in zip(ax.flat, DIRECTIONS):
            clip = lambda v: [min(x, 4.2) if x == x else x for x in v]   # noqa: E731  inf -> top
            a.plot(t, clip(meas[n]), lw=0.9, label='measured (Gazebo)')
            a.plot(t, clip(pred[n]), '--', lw=0.9, label='predicted (ray-traced)')
            a.set(title=n, ylabel='closest zone (m)')
            a.grid(alpha=0.3)
            a.legend(fontsize=8)
        for a in ax[-1]:
            a.set_xlabel('time (s)')
        fig.tight_layout()
        out = args.log.with_name(args.log.stem + '_tof.png')
        fig.savefig(out, dpi=120)
        print('Plot:', out)


if __name__ == '__main__':
    main()
