#!/usr/bin/env python3
"""SLAM test flight: no Gazebo, no Betaflight, runs on any computer.

  python3 tools/slam_sim.py                             # NanoSLAM, 150 s in worlds/loop.sdf
  python3 tools/slam_sim.py --method graphslam          # graph SLAM for sparse sensing
  python3 tools/slam_sim.py --gyro-bias-dps 0.3         # worse odometry
  python3 tools/slam_sim.py --zones 4                   # our Gazebo model's 4 x 4 zones
  python3 tools/slam_sim.py --no-slam                   # fly on odometry only (baseline)
  python3 tools/slam_sim.py --compare --seeds 5         # both methods, same flights, table

Methods: nanoslam (msqto_sim/nanoslam, guide 6) stops at corners to spin and scan;
graphslam (msqto_sim/sparse_gslam, guide 7) corrects continuously with wall lines and
closes loops by matching against submaps, without stopping.

A drone explores a world file the way the NanoSLAM drone does (msqto_sim/nanoslam/
explore.py): it follows the corridor using the ToF distances directly and turns at
walls, so it never needs its position to stay out of the walls. Its position estimate
comes from odometry that drifts (the stand-in for NanoSLAM's optical-flow deck, which we do not
have: velocity with a scale error and noise, yaw from a gyro with a bias), corrected
by the SLAM method at every loop closure. The four horizontal ToF
sensors are ray-cast against the world (tof_model.cast, 1 cm noise), 7.5 frames/s as
on the NanoSLAM drone. When NanoSLAM asks for a scan the drone stops (flying to the
stored scan's position first, steering on its estimate, for a loop closure) and spins
45 deg and back. After --duration seconds it stops.

The drone itself is kinematic (velocity follows the command with a 0.3 s lag, level
attitude): the test is about the estimation, not the flight dynamics.

Prints, like Table III of the NanoSLAM paper, the position RMSE of odometry alone, of
NanoSLAM's online estimate (what the controller flew on) and of the final optimised
path, plus the map error (distance of each map point to the nearest real wall); writes
logs/<method>_<world>_<time>.csv and, if matplotlib is installed, a _slam.png plot.
"""
import argparse
import csv
import math
import random
import sys
import time
from dataclasses import dataclass, field, fields
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

from msqto_sim import planner, tof_model  # noqa: E402
from msqto_sim.nanoslam import FrameExtractor, NanoSLAM, NanoSlamConfig, se2  # noqa: E402
from msqto_sim.nanoslam.explore import Explorer  # noqa: E402
from msqto_sim.sparse_gslam import GraphSlamConfig, SparseGraphSLAM  # noqa: E402

FRAME_DT = 1 / 7.5          # s, NanoSLAM processes every second 15 Hz ToF frame
SUBSTEPS = 4


@dataclass
class SimConfig:
    world: str = str(SIM / 'worlds/loop.sdf')
    duration: float = 150.0         # s of exploring
    zones: int = 8                  # zones per side (VL53L5CX: 4 or 8)
    max_range: float = 0.8          # m, frame points beyond this are dropped (NanoSLAM: 0.8)
    tof_noise: float = 0.01         # m, 1 sigma
    speed: float = 0.4              # m/s cruise (NanoSLAM explores at 0.4)
    # odometry errors (optical-flow-like): what SLAM has to correct
    odom_scale_x: float = 0.05      # forward velocity read 5 % too high
    odom_scale_y: float = -0.03     # sideways velocity read 3 % too low
    vel_noise: float = 0.02         # m/s, 1 sigma per frame
    gyro_bias_dps: float = 0.1      # deg/s constant yaw-rate error (0.1: odometry about as
                                    # good as the paper's flow deck, 30-45 cm RMSE)
    gyro_noise_dps: float = 0.2     # deg/s, 1 sigma per frame
    seed: int = 1
    method: str = 'nanoslam'        # or 'graphslam'
    slam: bool = True
    slam_cfg: NanoSlamConfig = field(default_factory=NanoSlamConfig)
    gslam_cfg: GraphSlamConfig = field(default_factory=GraphSlamConfig)


class Drone:
    """True state + drifting odometry."""

    RADIUS = 0.05     # m, drone body (frame + props) for wall contact

    def __init__(self, cfg, rng, obstacles):
        self.cfg, self.rng, self.obstacles = cfg, rng, obstacles
        self.collisions = 0
        self.true = (0.0, 0.0, 0.0)
        self.odom = (0.0, 0.0, 0.0)
        self.v_body = [0.0, 0.0]
        self.yaw_rate = 0.0
        self.t = 0.0

    def step(self, v_cmd_body, yaw_rate_cmd, dt):
        """Fly for dt with a body-frame velocity / yaw-rate command; update odometry."""
        c, g = self.cfg, self.rng.gauss
        h = dt / SUBSTEPS
        moved_body = [0.0, 0.0]
        turned = 0.0
        for _ in range(SUBSTEPS):
            a = min(1.0, h / 0.3)
            for i in range(2):
                self.v_body[i] += (v_cmd_body[i] - self.v_body[i]) * a
            self.yaw_rate += (yaw_rate_cmd - self.yaw_rate) * min(1.0, h / 0.15)
            step = (self.v_body[0] * h, self.v_body[1] * h, self.yaw_rate * h)
            new = se2.compose(self.true, step)
            if any(o.contains((new[0], new[1], 0.8), grow=self.RADIUS) for o in self.obstacles):
                # touched a wall: a real drone would crash; here it stops against it
                if math.hypot(*self.v_body) > 0.05:
                    self.collisions += 1
                self.v_body = [0.0, 0.0]
                step = (0.0, 0.0, step[2])
                new = (self.true[0], self.true[1], se2.wrap(self.true[2] + step[2]))
            self.true = new
            moved_body[0] += step[0]
            moved_body[1] += step[1]
            turned += step[2]
        # odometry: what a flow deck + gyro would report for this interval
        meas = ((1 + c.odom_scale_x) * moved_body[0] + g(0, c.vel_noise) * dt,
                (1 + c.odom_scale_y) * moved_body[1] + g(0, c.vel_noise) * dt,
                turned + math.radians(c.gyro_bias_dps + g(0, c.gyro_noise_dps)) * dt)
        self.odom = se2.compose(self.odom, meas)
        self.t += dt


class ToF:
    """The four horizontal sensors, ray-cast from the true pose (middle rows only)."""

    def __init__(self, cfg, obstacles, extractor, rng):
        self.obstacles, self.ex, self.rng, self.noise = obstacles, extractor, rng, cfg.tof_noise
        self.height = 0.8
        n = cfg.zones
        self.dirs = tof_model.zone_directions(n)
        lo = n // 2 - 1                                  # + the centre zones (exploration)
        self.needed = {r * n + col for r in set(extractor.rows) | {lo, lo + 1} for col in range(n)}

    def zones(self, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        out = {}
        for name in ('front', 'back', 'left', 'right'):
            xyz, rpy = tof_model.SENSORS[name]
            origin = (x + c * xyz[0] - s * xyz[1], y + s * xyz[0] + c * xyz[1], self.height + xyz[2])
            a = yaw + rpy[2]
            ca, sa = math.cos(a), math.sin(a)
            ranges = []
            for k, d in enumerate(self.dirs):
                if k not in self.needed:
                    ranges.append(math.inf)
                    continue
                w = (ca * d[0] - sa * d[1], sa * d[0] + ca * d[1], d[2])
                r = tof_model.cast(self.obstacles, origin, w)
                if math.isfinite(r):
                    r += self.rng.gauss(0.0, self.noise)
                ranges.append(r)
            out[name] = ranges
        return out


def wall_distance(obstacles, p, z=0.8):
    return min(o.distance((p[0], p[1], z)) for o in obstacles)


def run(cfg, log_path=None, quiet=False):
    rng = random.Random(cfg.seed)
    obstacles = [o for o in planner.load_obstacles(cfg.world) if not o.name.startswith('ground/')]
    ex = FrameExtractor(cfg.zones, max_range=cfg.max_range)
    if cfg.method == 'graphslam':
        slam = SparseGraphSLAM(cfg.gslam_cfg)
    else:
        cfg.slam_cfg.corner_scale = cfg.zones / 8
        slam = NanoSLAM(cfg.slam_cfg)
    nano = cfg.method != 'graphslam'
    drone = Drone(cfg, rng, obstacles)
    tof = ToF(cfg, obstacles, ex, random.Random(cfg.seed + 1))
    rows, events = [], []
    explorer = Explorer(cfg.zones, cfg.speed)
    last = {'zones': None}

    def believed():
        return slam.pose() if cfg.slam and slam.pose() else drone.odom

    def frame():
        """One 7.5 Hz step: sense, feed SLAM, log. Returns the SLAM event."""
        last['zones'] = tof.zones(drone.true)
        pts = ex.points(last['zones'])
        ev = slam.update(drone.odom, pts)
        rows.append({'t': round(drone.t, 3), 'true': drone.true, 'odom': drone.odom,
                     'online': slam.pose(), 'points': len(pts), 'event': ev['type'] if ev else ''})
        if ev and ev['type'] in ('optimized', 'loop'):
            ev['t'] = drone.t
        if ev and ev['type'] == 'loop' and not quiet and ev['accepted']:
            jump = ev['jump']
            print(f'[{drone.t:6.1f} s] loop closure keyframe {ev["cur_kf"]} -> submap at keyframe {ev["ref_kf"]}: '
                  f'score {ev["score"]:.2f}; pose corrected by {math.hypot(jump[0], jump[1]) * 100:.1f} cm, '
                  f'{math.degrees(jump[2]):.1f} deg')
        if ev and ev['type'] == 'optimized':
            events.append(ev)
            if not quiet:
                state = 'accepted' if ev['accepted'] else 'REJECTED'
                jump = ev.get('jump', (0, 0, 0))
                extra = f', constraint {ev["constraint"]:.2f}' if 'constraint' in ev else ''
                print(f'[{drone.t:6.1f} s] loop closure scan {ev["cur"]} -> {ev["ref"]}: ICP rms '
                      f'{ev["icp_rms"] * 100:.1f} cm, {ev["icp_matched"] * 100:.0f}% matched{extra}, {state}; '
                      f'pose corrected by {math.hypot(jump[0], jump[1]) * 100:.1f} cm, '
                      f'{math.degrees(jump[2]):.1f} deg')
        return ev

    def fly(target_xy=None, yaw_target=None, until=None, max_s=60.0, speed=None, explore=False):
        """Fly to a point (believed frame) and/or turn to a yaw, or explore; returns a
        SLAM scan event if one arrives (the caller handles it), else None."""
        t0 = drone.t
        while drone.t - t0 < max_s:
            x, y, yaw = believed()
            v_world = [0.0, 0.0]
            done = True
            if explore:
                v = explorer.step(last['zones'], FRAME_DT)
                if v is None:
                    return {'type': 'dead_end'}
                c, s = math.cos(yaw), math.sin(yaw)        # yaw is held at 0: body ~ estimate frame
                v_world = [c * v[0] - s * v[1], s * v[0] + c * v[1]]
                yaw_target, done = 0.0, False
            if target_xy is not None:
                dx, dy = target_xy[0] - x, target_xy[1] - y
                dist = math.hypot(dx, dy)
                if dist > 0.05:
                    done = False
                    v = min(speed or cfg.speed, 1.2 * dist)
                    v_world = [v * dx / dist, v * dy / dist]
            yaw_rate = 0.0
            if yaw_target is not None:
                err = se2.wrap(yaw_target - yaw)
                if abs(err) > math.radians(1):
                    done = False
                yaw_rate = max(-0.4, min(0.4, 2.0 * err))
            if until is not None:
                done = until()
            if done and until is None and math.hypot(*drone.v_body) < 0.05:
                return None
            if done and until is not None:
                return None
            c, s = math.cos(yaw), math.sin(yaw)
            v_body = (c * v_world[0] + s * v_world[1], -s * v_world[0] + c * v_world[1])
            drone.step(v_body, yaw_rate, FRAME_DT)
            ev = frame()
            if ev and ev['type'] == 'scan' and cfg.slam and nano:
                return ev
            if explore and drone.t >= cfg.duration:
                return None
        return None

    def do_scan(ev):
        """Stop (go to the stored scan first if it is a loop closure), then scan = spin."""
        explorer.stop()
        here = believed()[:2]
        fly(ev['goto'] if ev.get('loop') else here, speed=0.3)
        if not slam.start_scan():
            return
        yaw0 = believed()[2]
        fly(yaw_target=yaw0 + math.pi / 4, until=None)                  # 45 deg ...
        fly(yaw_target=yaw0)                                            # ... and back
        n0 = len(rows)
        fly(until=lambda: slam.state != 'scanning' or len(rows) - n0 > 40)

    t_wall = time.time()
    frame()                                     # first frame, then the first scan here
    if cfg.slam and nano:
        slam.start_scan()
        yaw0 = believed()[2]
        fly(yaw_target=yaw0 + math.pi / 4)
        fly(yaw_target=yaw0)
    while drone.t < cfg.duration:
        ev = fly(explore=True, max_s=cfg.duration)
        if ev is None:
            break
        if ev['type'] == 'dead_end':
            if not quiet:
                print(f'[{drone.t:6.1f} s] dead end: stop')
            break
        do_scan(ev)
    explorer.stop()
    fly(believed()[:2])                         # stop

    # ---- results
    final = slam.trajectory()
    def rmse(key_or_list):
        if isinstance(key_or_list, str):
            est = [r[key_or_list] for r in rows]
        else:
            est = key_or_list
        d = [math.hypot(e[0] - r['true'][0], e[1] - r['true'][1]) for e, r in zip(est, rows)]
        return math.sqrt(sum(v * v for v in d) / len(d)), max(d), d
    res = {'rows': rows, 'loops': slam.loops, 'rejected': slam.rejected, 'scans': slam.scans,
           'frames': len(rows), 'time_s': drone.t, 'wall_s': time.time() - t_wall,
           'collisions': drone.collisions, 'method': cfg.method if cfg.slam else 'odometry',
           'attempts': getattr(slam, 'attempts', len(slam.loops) + len(slam.rejected))}
    res['odom_rmse'], res['odom_max'], _ = rmse('odom')
    res['online_rmse'], res['online_max'], _ = rmse('online')
    res['final_rmse'], res['final_max'], _ = rmse(final)
    def map_err(poses):
        pts = [se2.apply(p, q) for p, f in zip(poses, slam.frames) for q in f]
        d = [wall_distance(obstacles, p) for p in pts[::3]]
        return math.sqrt(sum(v * v for v in d) / len(d)) if d else math.nan, pts
    res['map_odom_rmse'], res['map_odom'] = map_err([r['odom'] for r in rows])
    res['map_slam_rmse'], res['map_slam'] = map_err(final)
    res['final'] = final
    res['obstacles'] = obstacles

    if log_path:
        with open(log_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'true_x', 'true_y', 'true_yaw', 'odom_x', 'odom_y', 'odom_yaw',
                        'online_x', 'online_y', 'online_yaw', 'final_x', 'final_y', 'final_yaw',
                        'frame_points', 'event'])
            for r, fp in zip(rows, final):
                w.writerow([r['t'], *[round(v, 4) for v in r['true']], *[round(v, 4) for v in r['odom']],
                            *[round(v, 4) for v in r['online']], *[round(v, 4) for v in fp],
                            r['points'], r['event']])
    return res


def report(res, cfg):
    print(f'\n{res["method"]}: flight {res["time_s"]:.0f} s, {res["frames"]} frames, {len(res["scans"])} scans '
          f'(stops), {len(res["loops"])} loop closures accepted, {len(res["rejected"])} rejected '
          f'(computed in {res["wall_s"]:.1f} s)')
    if res['collisions']:
        print(f'WALL CONTACT {res["collisions"]} times (a real drone would have crashed)')
    print(f'{"":28s} {"RMSE cm":>8s} {"max cm":>8s}')
    name = {'nanoslam': 'NanoSLAM', 'graphslam': 'graph SLAM'}.get(res['method'], 'SLAM')
    print(f'{"position, odometry only":28s} {res["odom_rmse"] * 100:8.1f} {res["odom_max"] * 100:8.1f}')
    if cfg.slam:
        print(f'{"position, " + name + " online":28s} {res["online_rmse"] * 100:8.1f} {res["online_max"] * 100:8.1f}')
        print(f'{"position, " + name + " final":28s} {res["final_rmse"] * 100:8.1f} {res["final_max"] * 100:8.1f}')
    print(f'{"map, odometry poses":28s} {res["map_odom_rmse"] * 100:8.1f}')
    if cfg.slam:
        print(f'{"map, " + name + " final poses":28s} {res["map_slam_rmse"] * 100:8.1f}')


def plot(res, out):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        print('(matplotlib not installed: no plot)')
        return
    fig, ax = plt.subplots(1, 2, figsize=(15, 6.5), gridspec_kw={'width_ratios': [1.3, 1]})
    a = ax[0]
    for o in res['obstacles']:
        lo, hi = o.world_aabb()
        a.add_patch(Rectangle((lo[0], lo[1]), hi[0] - lo[0], hi[1] - lo[1], color='0.75'))
    rows = res['rows']
    a.plot(*zip(*res['map_odom'][::2]), '.', ms=1, color='C3', alpha=0.25, label='map, odometry poses')
    a.plot(*zip(*res['map_slam'][::2]), '.', ms=1, color='C0', alpha=0.5, label='map, SLAM poses')
    a.plot([r['true'][0] for r in rows], [r['true'][1] for r in rows], 'k-', lw=1.2, label='truth')
    a.plot([r['odom'][0] for r in rows], [r['odom'][1] for r in rows], '-', color='C3', lw=1, label='odometry')
    a.plot([p[0] for p in res['final']], [p[1] for p in res['final']], '--', color='C0', lw=1.2,
           label=f'{res["method"]} (final)')
    for s in res['scans']:
        a.plot(s['x'], s['y'], 'o', mfc='none', color='C2' if s['loop_with'] is None else 'C1', ms=8)
    for lp in res['loops']:
        p, q = res['final'][lp['cur']], res['final'][lp['ref']]
        a.plot([p[0], q[0]], [p[1], q[1]], '-', color='C1', lw=2)
    if res['scans']:
        a.plot([], [], 'o', mfc='none', color='C2', label='reference scan')
        a.plot([], [], 'o', mfc='none', color='C1', label='loop-closure scan')
    if res['loops']:
        a.plot([], [], '-', color='C1', lw=2, label='loop closure')
    a.set(xlabel='x (m)', ylabel='y (m)', title='Top view')
    a.set_aspect('equal', adjustable='datalim')
    a.legend(fontsize=7, loc='upper right')
    a.grid(alpha=0.3)
    a = ax[1]
    t = [r['t'] for r in rows]
    for key, lab, col in (('odom', 'odometry only', 'C3'), ('online', 'SLAM online', 'C0')):
        a.plot(t, [math.hypot(r[key][0] - r['true'][0], r[key][1] - r['true'][1]) * 100 for r in rows],
               color=col, lw=1, label=lab)
    a.plot(t, [math.hypot(p[0] - r['true'][0], p[1] - r['true'][1]) * 100 for p, r in zip(res['final'], rows)],
           '--', color='C0', lw=1, label='SLAM final')
    for lp in res['loops']:
        a.axvline(lp['t'], color='C1', lw=0.8, alpha=0.6)
    a.set(xlabel='time (s)', ylabel='position error (cm)', title='Position error (orange lines: loop closures)')
    a.grid(alpha=0.3)
    a.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print('Plot:', out)


def compare(cfg, seeds):
    """Both methods (and odometry alone) on the same worlds / odometry errors / seeds."""
    import copy
    print(f'{"seed":>4s} {"method":10s} {"loops":>6s} {"stops":>5s} {"odom cm":>8s} {"online cm":>9s} '
          f'{"final cm":>8s} {"map odom":>8s} {"map SLAM":>8s} {"crash":>5s} {"cpu s":>6s}')
    summary = {}
    for seed in range(1, seeds + 1):
        for method in ('nanoslam', 'graphslam'):
            c = copy.deepcopy(cfg)
            c.seed, c.method = seed, method
            r = run(c, quiet=True)
            summary.setdefault(method, []).append(r)
            print(f'{seed:4d} {method:10s} {len(r["loops"]):3d}/{r["attempts"]:<2d} {len(r["scans"]):5d} '
                  f'{r["odom_rmse"] * 100:8.1f} {r["online_rmse"] * 100:9.1f} {r["final_rmse"] * 100:8.1f} '
                  f'{r["map_odom_rmse"] * 100:8.1f} {r["map_slam_rmse"] * 100:8.1f} {r["collisions"]:5d} '
                  f'{r["wall_s"]:6.1f}')
    print('\nmean over seeds:')
    for method, rs in summary.items():
        m = lambda k: sum(r[k] for r in rs) / len(rs) * 100  # noqa: E731
        print(f'  {method:10s} odometry {m("odom_rmse"):5.1f} cm -> online {m("online_rmse"):5.1f}, '
              f'final {m("final_rmse"):5.1f} cm; map {m("map_odom_rmse"):5.1f} -> {m("map_slam_rmse"):5.1f} cm; '
              f'crashes {sum(r["collisions"] > 0 for r in rs)}/{len(rs)}')
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    skip = ('slam_cfg', 'gslam_cfg', 'slam')
    for f in fields(SimConfig):
        if f.name in skip:
            continue
        ap.add_argument('--' + f.name.replace('_', '-'), type=type(f.default), default=f.default,
                        help=f'(default {f.default})')
    ap.add_argument('--no-slam', action='store_true', help='fly on odometry only')
    ap.add_argument('--compare', action='store_true', help='run both methods on --seeds seeds and tabulate')
    ap.add_argument('--seeds', type=int, default=5, help='with --compare (default 5)')
    for f in fields(NanoSlamConfig):
        if f.name != 'corner_scale':
            ap.add_argument('--slam-' + f.name.replace('_', '-'), type=type(f.default), default=f.default,
                            help=f'NanoSLAM (default {f.default})')
    for f in fields(GraphSlamConfig):
        ap.add_argument('--gslam-' + f.name.replace('_', '-'), type=type(f.default), default=f.default,
                        help=f'graph SLAM (default {f.default})')
    args = ap.parse_args()
    cfg = SimConfig(**{f.name: getattr(args, f.name) for f in fields(SimConfig) if f.name not in skip})
    cfg.slam = not args.no_slam
    cfg.slam_cfg = NanoSlamConfig(**{f.name: getattr(args, 'slam_' + f.name)
                                     for f in fields(NanoSlamConfig) if f.name != 'corner_scale'})
    cfg.gslam_cfg = GraphSlamConfig(**{f.name: getattr(args, 'gslam_' + f.name) for f in fields(GraphSlamConfig)})
    if args.compare:
        compare(cfg, args.seeds)
        return
    logs = SIM / 'logs'
    logs.mkdir(exist_ok=True)
    stem = f'{cfg.method if cfg.slam else "odometry"}_{Path(cfg.world).stem}_{time.strftime("%Y%m%d_%H%M%S")}'
    res = run(cfg, log_path=logs / f'{stem}.csv')
    report(res, cfg)
    print('CSV:', logs / f'{stem}.csv')
    plot(res, logs / f'{stem}_slam.png')


if __name__ == '__main__':
    main()
