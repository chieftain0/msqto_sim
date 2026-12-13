#!/usr/bin/env python3
"""Graph SLAM on near-perfect odometry, through the same Flight code as fly.py (dry run).

  python3 tools/slam_truth_odom.py worlds/curved.sdf missions/curved.json [--gyro-bias-dps 0.1]
                                   [--manhattan-deg 2] [--out logs]

Odometry = the simulated drone's true pose, plus a yaw drift of --gyro-bias-dps (the
error a real gyro adds). This isolates graph SLAM from the guide-4 ToF odometry, which
assumes flat axis-aligned walls and fails in worlds/curved.sdf (docs/9_curved_world.md).
Analyse the log with tools/plot_slam.py <log> --world <world>.
"""
import argparse
import json
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(SIM), str(SIM / 'tools')]

import dry_run  # noqa: E402


class TruthOdom:
    """The simulated drone's true state, as an odometry source for GraphSlamSource."""

    def __init__(self):
        from msqto_sim import bf_link
        self.t = bf_link.GroundTruth()

    def start(self):
        self.t.start()

    def get(self):
        return self.t.get()

    def true_state(self):
        return self.t.get()[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('world', type=Path)
    ap.add_argument('mission', type=Path)
    ap.add_argument('--gyro-bias-dps', type=float, default=0.1)
    ap.add_argument('--manhattan-deg', type=float, default=0.0)
    ap.add_argument('--out', type=Path, default=SIM / 'logs')
    args = ap.parse_args()
    dry_run.install(args.world)
    from msqto_sim import flight, tof
    from msqto_sim.slam_estimate import GraphSlamSource, GraphSlamSourceConfig
    from msqto_sim.sparse_gslam import GraphSlamConfig
    tof_array = tof.ToFArray()
    src = GraphSlamSource(TruthOdom(), tof_array, GraphSlamSourceConfig(gyro_bias_dps=args.gyro_bias_dps),
                          GraphSlamConfig(manhattan_deg=args.manhattan_deg))
    spec = json.loads(args.mission.read_text())
    fl = flight.Flight(cfg=flight.FlightConfig(log_dir=args.out), tof=tof_array, source=src)
    fl.preflight()
    path = fl.open_log('truthodom')
    fl.arm()
    fl.takeoff(spec['height_m'])
    try:
        fl.follow([(w[0], w[1], spec['height_m']) for w in spec['waypoints']], hold=0.0)
        fl.land()
    finally:
        fl.close_log()
        src.save(path)
        print('Log:', path)


if __name__ == '__main__':
    main()
