#!/usr/bin/env python3
"""Fly the simulated MSQTO drone: Betaflight SITL holds attitude, this script flies the sticks.

Start Betaflight and Gazebo first (scripts/start_betaflight.sh, scripts/start_gazebo.sh),
close Betaflight Configurator, then for example:

  /usr/bin/python3 fly.py check                      # run first: take-off, tilt test, land
  /usr/bin/python3 fly.py hover                      # 1.0 m, hold 10 s, land
  /usr/bin/python3 fly.py rise                       # 1.0 -> 1.4 -> 0.6 -> 1.0 m
  /usr/bin/python3 fly.py waypoints missions/square.json
  /usr/bin/python3 fly.py waypoints missions/helix.csv --z-offset 0.3   # CSV x,y,z from the take-off point
  /usr/bin/python3 fly.py waypoints missions/helix.csv --z-offset 0.3 --smooth   # fly through, no stops
  /usr/bin/python3 fly.py waypoints missions/square.json --yaw-mode face        # nose along each leg
  /usr/bin/python3 fly.py navigate --goal 5.25 0     # obstacle_course world: plan with A*, fly, use ToF
  /usr/bin/python3 fly.py navigate --noisy --drift-xy 0.05   # M2: fly on a noisy, drifting position
  /usr/bin/python3 fly.py waypoints missions/corridor.json --estimator tof   # M3: corridor world, ToF only
  /usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original  # + the original sparse-gslam
  /usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original \
      --attitude ros2 --position ros2 --wall-heading     # the full pipeline (docs/3_localization_and_slam.md)
                                    # start ros2_localization/run.sh and sparse_gslam_ros/run_live.sh first

Every run writes logs/flight_<mission>_<time>.csv; plot it with tools/plot_flight.py.
Safety: aborts (throttle cut + disarm) on tilt > 30 deg, stale state, unexpected disarm,
or 0.8 m above the highest setpoint. Ctrl+C cuts throttle and disarms.
"""
import argparse
import csv
import dataclasses
import json
import math
from pathlib import Path

from msqto_sim.control import Gains
from msqto_sim.estimate import NoiseConfig, NoisyTruth
from msqto_sim.flight import Abort, Flight, FlightConfig
from msqto_sim.slam_original import GraphSlamSourceConfig
from msqto_sim.tof_estimate import ToFEstimatorConfig

HERE = Path(__file__).resolve().parent


def load_waypoints(path):
    """Waypoint file, JSON or CSV.

    CSV (e.g. missions/helix.csv): header x,y,z, one waypoint per row, offsets in metres
    from the take-off point (frame "start"), z = height above the floor, no pause at
    each waypoint.

    JSON, e.g. missions/square.json:
      frame      "world" (Gazebo coordinates) or "start" (offsets from the take-off point)
      height_m   height for waypoints given as [x, y]
      hold_s     pause at each waypoint (optional)
      waypoints  [[x, y], [x, y, h], ...]
    Returns (frame, [(x, y, h), ...], hold_s)."""
    if Path(path).suffix.lower() == '.csv':
        with open(path, newline='') as f:
            rows = list(csv.DictReader(f))
        if not rows or not {'x', 'y', 'z'} <= set(rows[0]):
            raise ValueError(f'{path}: needs a header line x,y,z and at least one row')
        return 'start', [(float(r['x']), float(r['y']), float(r['z'])) for r in rows], 0.0
    spec = json.loads(Path(path).read_text())
    frame = spec.get('frame', 'world')
    if frame not in ('world', 'start'):
        raise ValueError(f'{path}: frame must be "world" or "start", not {frame!r}')
    height = spec.get('height_m')
    points = []
    for wp in spec['waypoints']:
        if len(wp) == 2 and height is None:
            raise ValueError(f'{path}: waypoint {wp} has no height and the file has no height_m')
        points.append((float(wp[0]), float(wp[1]), float(wp[2] if len(wp) == 3 else height)))
    return frame, points, float(spec.get('hold_s', 1.0))


def add_dataclass_options(parser, cls, skip=(), prefix=''):
    """--kp-z, --xy-speed, ... straight from the Gains / FlightConfig defaults."""
    for f in dataclasses.fields(cls):
        if f.name not in skip:
            kind = type(f.default)
            if kind is bool:            # bool('False') is True: parse the words instead
                kind = lambda v: v.strip().lower() in ('1', 'true', 'yes', 'on')  # noqa: E731
            parser.add_argument('--' + prefix + f.name.replace('_', '-'), type=kind, default=f.default,
                                dest=prefix.replace('-', '_') + f.name, help=f'(default {f.default})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mission', choices=['check', 'hover', 'rise', 'waypoints', 'navigate'])
    ap.add_argument('file', nargs='?', help='waypoint file, .json or .csv (waypoints mission)')
    ap.add_argument('--world', type=Path, default=HERE / 'worlds/obstacle_course.sdf',
                    help='world the navigate planner reads obstacles from')
    ap.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'), default=(5.25, 0.0),
                    help='navigate: goal in world coordinates')
    ap.add_argument('--height', type=float, default=0.8, help='navigate: flight height (m)')
    ap.add_argument('--clearance', type=float, default=0.185,
                    help='navigate: min distance from drone centre to obstacles (m)')
    tof = ap.add_mutually_exclusive_group()
    tof.add_argument('--tof', dest='tof', action='store_true', default=None,
                     help='read ToF sensors and stop before obstacles (default for navigate)')
    tof.add_argument('--no-tof', dest='tof', action='store_false')
    ap.add_argument('--z-offset', type=float, default=0.0,
                    help='waypoints: add this to every waypoint height (m), e.g. when a file starts at z=0')
    ap.add_argument('--smooth', action='store_true',
                    help='waypoints/navigate: fly through the waypoints without stopping; the next '
                         'waypoint becomes the target within --accept-radius of the current one')
    ap.add_argument('--hold', type=float, help='waypoints: pause at each waypoint (s), overrides the file')
    state = ap.add_mutually_exclusive_group()
    state.add_argument('--noisy', action='store_true',
                       help='fly on ground truth made imperfect (noise, drift, delay; options below)')
    state.add_argument('--estimator', choices=['truth', 'tof', 'graphslam-original'], default='truth',
                       help='where position/velocity come from: Gazebo ground truth; estimated from the '
                            'ToF sensors + attitude only (guide 4; needs walls in range); or that estimate '
                            'corrected by the original sparse-gslam (docs/3_localization_and_slam.md)')
    ap.add_argument('--attitude', choices=['truth', 'ros2', 'betaflight'], default='truth',
                    help='with --estimator tof / graphslam-original: roll, pitch, yaw from '
                         "Gazebo's perfect attitude (default); from the drone's noisy IMU through "
                         'ROS 2 imu_filter_madgwick + robot_localization (start ros2_localization/run.sh); '
                         "or Betaflight's own attitude over MSP (msqto_sim/bf_attitude.py)")
    ap.add_argument('--position', choices=['slam', 'ros2', 'odom-ekf'], default='slam',
                    help="with --estimator graphslam-original: fly on the original sparse-gslam's "
                         'corrected guide-4 odometry (default); on robot_localization\'s map EKF, which '
                         'fuses that pose with the IMU and the ToF velocity (step B; --attitude ros2); or '
                         'the simplified flow: guide 4 -> one robot_localization EKF (odom -> base_link) '
                         '-> sparse-gslam (map -> odom) (start ros2_localization/run.sh odom; '
                         'msqto_sim/ros2_odom.py)')
    ap.add_argument('--wall-heading', action='store_true',
                    help='walls along x / y assumed: guide 4 corrects its heading drift from straight '
                         'walls (--wall-yaw); with --position ros2 the map EKF also gets a heading from '
                         'them (msqto_sim/wall_heading.py)')
    add_dataclass_options(ap.add_argument_group('outer-loop gains'), Gains)
    add_dataclass_options(ap.add_argument_group('flight settings'), FlightConfig, skip=('log_dir',))
    add_dataclass_options(ap.add_argument_group('position error model (with --noisy)'), NoiseConfig)
    add_dataclass_options(ap.add_argument_group('ToF estimator, guide 4 (with --estimator tof or graphslam-original)'),
                          ToFEstimatorConfig)
    add_dataclass_options(ap.add_argument_group('graph SLAM source (with --estimator graphslam-original)'),
                          GraphSlamSourceConfig)
    args = ap.parse_args()

    waypoints = None
    if args.mission == 'waypoints':
        if not args.file:
            ap.error('waypoints needs a file, e.g. missions/square.json')
        frame, waypoints, hold = load_waypoints(args.file)
        waypoints = [(x, y, h + args.z_offset) for x, y, h in waypoints]
        if args.hold is not None:
            hold = args.hold
        lowest = min(h for _, _, h in waypoints)
        if lowest < 0.15:
            ap.error(f'lowest waypoint is {lowest:.2f} m above the floor; the drone cannot fly that low '
                     f'reliably. Raise it with --z-offset {0.3 - lowest:.2f}')
    if args.position == 'ros2' and (args.estimator != 'graphslam-original' or args.attitude != 'ros2'):
        ap.error('--position ros2 needs --estimator graphslam-original --attitude ros2')
    if args.position == 'odom-ekf' and (args.estimator != 'graphslam-original' or args.attitude == 'ros2'):
        ap.error('--position odom-ekf needs --estimator graphslam-original and --attitude betaflight '
                 '(or truth): its ROS 2 side (run.sh odom) has no IMU filter')
    if args.wall_heading and args.estimator not in ('tof', 'graphslam-original'):
        ap.error('--wall-heading needs --estimator tof or graphslam-original')
    use_tof = args.tof if args.tof is not None else args.mission == 'navigate'
    if args.estimator in ('tof', 'graphslam-original'):
        if args.tof is False:
            ap.error(f'--estimator {args.estimator} needs the ToF sensors (drop --no-tof)')
        use_tof = True

    gains = Gains(**{f.name: getattr(args, f.name) for f in dataclasses.fields(Gains)})
    cfg = FlightConfig(**{f.name: getattr(args, f.name) for f in dataclasses.fields(FlightConfig)
                          if f.name != 'log_dir'})
    tof_array = None
    if use_tof:
        from msqto_sim.tof import ToFArray
        tof_array = ToFArray()
    source = None
    if args.noisy:
        noise = NoiseConfig(**{f.name: getattr(args, f.name) for f in dataclasses.fields(NoiseConfig)})
        source = NoisyTruth(noise)
        print(f'[info] noisy position: {noise}')
    elif args.estimator in ('tof', 'graphslam-original'):
        from msqto_sim.tof_estimate import ToFEstimator
        est_cfg = ToFEstimatorConfig(**{f.name: getattr(args, f.name) for f in dataclasses.fields(ToFEstimatorConfig)})
        if args.wall_heading:
            est_cfg.wall_yaw = True     # walls along x / y assumed anyway: guide 4 uses them for its heading too
        if args.gyro_bias_dps:
            # test gyro bias goes into the IMU heading guide 4 reads, as a real gyro's would (so the
            # wall heading correction sees it), not into SLAM's odometry after guide 4
            est_cfg.test_gyro_bias_dps = args.gyro_bias_dps
        imu = None
        if args.attitude == 'ros2':
            from msqto_sim.ros2_attitude import Ros2Attitude
            imu = Ros2Attitude()
        elif args.attitude == 'betaflight':
            from msqto_sim.bf_attitude import BetaflightAttitude
            imu = BetaflightAttitude()
        source = ToFEstimator(tof_array, imu=imu, cfg=est_cfg)
        print('[info] position and velocity from the ToF sensors + attitude only (no ground truth)'
              + {'ros2': '; attitude from the IMU via ROS 2', 'betaflight': "; attitude: Betaflight's (MSP)"}
              .get(args.attitude, "; attitude: Gazebo's (perfect)"))
        if args.estimator == 'graphslam-original':
            from msqto_sim.slam_original import OriginalGraphSlamSource
            src_cfg = GraphSlamSourceConfig(**{f.name: getattr(args, f.name)
                                               for f in dataclasses.fields(GraphSlamSourceConfig)})
            src_cfg.gyro_bias_dps = 0.0     # applied in guide 4's IMU heading instead (est_cfg above)
            if args.position == 'odom-ekf':
                from msqto_sim.ros2_odom import Ros2OdomSource
                source = Ros2OdomSource(source)
                print('[info] ... fused by robot_localization (one EKF, odom -> base_link: guide 4 pose + '
                      'velocity; start ros2_localization/run.sh odom)')
            source = OriginalGraphSlamSource(source, tof_array, src_cfg)
            print(f'[info] ... corrected by the ORIGINAL sparse-gslam (C++, Docker: sparse_gslam_ros/run_live.sh); '
                  f'test errors: odometry scale {src_cfg.odom_scale:+.0%}, '
                  f'gyro bias {est_cfg.test_gyro_bias_dps} deg/s (in the IMU heading guide 4 reads)')
            if args.position == 'ros2':
                from msqto_sim.ros2_fused import Ros2FusedSource
                source = Ros2FusedSource(source, imu, wall_heading=args.wall_heading)
                print('[info] ... fused by robot_localization (map EKF: IMU + ToF velocity + SLAM pose'
                      + (' + wall heading' if args.wall_heading else '') + '); flying on the map EKF')
    fl = Flight(gains, cfg, tof_array, source)

    status = 'COMPLETE'
    log_path = None
    try:
        fl.preflight()
        if args.mission == 'navigate':
            from msqto_sim.planner import plan
            _, _, path = plan(args.world, fl.home, args.goal, args.height, clearance=args.clearance)
            waypoints = [(x, y, args.height) for x, y in path[1:]]
            if not waypoints:
                raise Abort('the goal is where the drone already is')
            hold = 0.5
            length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            fl.note(f'planned {len(waypoints)} waypoints, {length:.2f} m: '
                    + ' '.join(f'({x:.2f},{y:.2f})' for x, y, _ in waypoints))
        elif args.mission == 'waypoints' and frame == 'start':
            waypoints = [(fl.home[0] + x, fl.home[1] + y, h) for x, y, h in waypoints]
        log_path = fl.open_log(args.mission)
        fl.arm()

        if args.mission == 'check':
            fl.takeoff(0.5)
            fl.hold(3.0, 'hold')
            fl.note('recovery check (+-5 deg steps)')
            fl.recovery_check(0.5)
        elif args.mission == 'hover':
            fl.takeoff(1.0)
            fl.hold(10.0, 'hold')
        elif args.mission == 'rise':
            fl.takeoff(1.0)
            for h in (1.0, 1.4, 0.6, 1.0):
                fl.go_to(fl.home[0], fl.home[1], h, hold=4.0, phase='rise')
        else:   # waypoints / navigate
            fl.takeoff(waypoints[0][2])
            if args.smooth:
                errors = fl.follow_smooth(waypoints, hold=hold)
                fl.note(f'closest approach to each waypoint: mean {sum(errors) / len(errors) * 100:.1f} cm, '
                        f'max {max(errors) * 100:.1f} cm')
            else:
                errors = fl.follow(waypoints, hold=hold)
                fl.note(f'max waypoint error {max(errors) * 100:.1f} cm')
        fl.land()
    except Abort as e:
        status = f'ABORTED: {e}'
    except KeyboardInterrupt:
        status = 'ABORTED: Ctrl+C'
    except Exception as e:  # noqa: BLE001 - always disarm, whatever went wrong
        status = f'ABORTED ({type(e).__name__}): {e}'
        import traceback
        traceback.print_exc()
    finally:
        fl.rc.kill()
        fl.close_log()
        if log_path:
            print(f'[info] CSV: {log_path}')
            if hasattr(source, 'save'):
                for path in source.save(log_path):
                    print(f'[info] SLAM: {path}')
        print(f'\n===== MISSION {args.mission.upper()}: {status} =====')


if __name__ == '__main__':
    main()
