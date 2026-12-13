"""Re-run guide-4 (msqto_sim/tof_estimate.py) offline on a flight's <log>_tof.csv (every ToF
frame it used, the attitude at each step and the Gazebo truth) and compare with the truth.
Use it to debug the odometry without flying, e.g. after changing ToFEstimatorConfig:

  python3 tools/tof_replay.py logs/flight_waypoints_<time>.csv [--from 25 --to 35] [--set lost_tol=0.5]

Prints the x / y error RMS and max and how often an axis was declared lost; with
--from/--to (IMU clock, the t column of _tof.csv) a trace of that window every 0.25 s.
"""
import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from msqto_sim.tof import DIRECTIONS  # noqa: E402
from msqto_sim.tof_estimate import ToFEstimator, ToFEstimatorConfig  # noqa: E402


class _Imu:
    st = None

    def start(self):
        pass

    def get(self):
        return self.st, 0.0


class _ToF:
    def __init__(self):
        self.cur = {}               # name -> (frame number, zones), as ToFArray.frames()

    def frames(self):
        return dict(self.cur)


def replay(tof_csv, cfg=None):
    """([(t, x, y, true_x, true_y, lost_x, lost_y)], estimator) from guide-4 re-run on tof_csv."""
    imu, tof = _Imu(), _ToF()
    est = ToFEstimator(tof, imu, cfg)
    count, out = {}, []
    with open(tof_csv) as f:
        for row in csv.DictReader(f):
            for n in DIRECTIONS:
                if row[n]:
                    count[n] = count.get(n, 0) + 1
                    tof.cur[n] = (count[n], [float(v) for v in row[n].split(';')])
            imu.st = {'t': float(row['t']), 'roll': float(row['roll']),
                      'pitch': float(row['pitch']), 'yaw': float(row['yaw'])}
            s, _ = est.get()
            if s is not None:
                out.append((imu.st['t'], s['pos'][0], s['pos'][1], float(row['true_x']),
                            float(row['true_y']), est.lost[0], est.lost[1]))
    return out, est


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log', help='the flight log (.csv); its _tof.csv is read')
    ap.add_argument('--from', dest='t0', type=float)
    ap.add_argument('--to', dest='t1', type=float, default=math.inf)
    ap.add_argument('--set', action='append', default=[], help='ToFEstimatorConfig field=value')
    a = ap.parse_args()
    cfg = ToFEstimatorConfig()
    for kv in a.set:
        k, v = kv.split('=')
        cur = getattr(cfg, k)
        setattr(cfg, k, v.lower() in ('1', 'true', 'yes') if isinstance(cur, bool) else type(cur)(v))
    res, est = replay(a.log[:-4] + '_tof.csv', cfg)
    if not res:
        sys.exit('no estimate (never a frame from every sensor?)')
    # truth starts at the drone's spawn point, the estimate at 0: compare displacements
    x0, y0 = res[0][3] - res[0][1], res[0][4] - res[0][2]
    ex, ey, last = [], [], None
    for t, x, y, tx, ty, lx, ly in res:
        tx, ty = tx - x0, ty - y0
        ex.append(x - tx)
        ey.append(y - ty)
        if a.t0 is not None and a.t0 <= t <= a.t1 and (last is None or t - last >= 0.25):
            last = t
            print(f'{t:7.2f}  true {tx:6.2f} {ty:6.2f}  replay {x:6.2f} {y:6.2f}  '
                  f'err {x - tx:+5.2f} {y - ty:+5.2f}  lost {"x" if lx else "-"}{"y" if ly else "-"}')
    rms = lambda v: math.sqrt(sum(e * e for e in v) / len(v))  # noqa: E731
    print(f'{len(res)} steps, {res[-1][0] - res[0][0]:.0f} s')
    print(f'x error RMS {rms(ex):.3f} m, max {max(map(abs, ex)):.3f} m')
    print(f'y error RMS {rms(ey):.3f} m, max {max(map(abs, ey)):.3f} m')
    print(f'axis declared lost {est.lost_count} times')
    if est.cfg.wall_yaw:
        print(f'wall headings applied {est.wall_yaw_n}, heading offset at the end {math.degrees(est.yaw_off):+.2f} deg')


if __name__ == '__main__':
    main()
