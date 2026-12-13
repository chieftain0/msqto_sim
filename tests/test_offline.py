#!/usr/bin/env python3
"""Offline checks: run anywhere, no Gazebo or Betaflight needed.

  python3 -m unittest discover -s tests -v        (from the simulation/ folder)

They catch mistakes in the maths, the generated model and the world files before
you spend time launching the simulator. They do NOT prove the drone flies.
"""
import json
import math
import socket
import sys
import threading
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

from msqto_sim import bf_link, planner  # noqa: E402
from msqto_sim.control import Gains, OuterLoop, angle_to_stick, rate_to_deflection  # noqa: E402
from msqto_sim.tof import closest_ahead  # noqa: E402


class StickMapping(unittest.TestCase):
    """Reference values from the version flown on 26 Oct 2026 (msqto_flight.py)."""

    def test_angle_to_stick(self):
        for deg, us in [(-30, 1154.4213828033767), (-5, 1373.8779570534648), (0, 1500.0),
                        (3, 1592.5256822209185), (12, 1708.9174104526942), (45, 1929.3370895278103)]:
            self.assertAlmostEqual(angle_to_stick(deg), us, places=9)

    def test_rate_curve_inverse(self):
        for rate in (-600, -60, -7, 0, 7, 60, 600):
            x = rate_to_deflection(rate)
            self.assertAlmostEqual(70 * x + 600 * x * abs(x), rate, places=9)

    def test_outer_loop_matches_flown_version(self):
        ctl = OuterLoop(Gains())
        st = {'pos': (0.1, -0.2, 0.9), 'vel': (0.05, 0.1, -0.02), 'roll': 3.0, 'pitch': -2.0, 'yaw': 30.0}
        self.assertAlmostEqual(ctl.altitude(1.0, 0.0, st, 0.02), 1656.3788446737303, places=9)
        self.assertAlmostEqual(ctl.altitude(1.0, 0.0, st, 0.02), 1656.4590032918748, places=9)
        roll, pitch = ctl.position((0.5, 0.5), st)
        self.assertAlmostEqual(roll, -2.2701845952174042, places=9)
        self.assertAlmostEqual(pitch, 4.002488375895126, places=9)
        self.assertAlmostEqual(OuterLoop(Gains(yaw_deadband_deg=0.0)).heading(10.0, st),
                               1603.1865014522382, places=9)

    def test_yaw_deadband(self):
        ctl = OuterLoop(Gains(yaw_deadband_deg=2.0))
        st = {'yaw': 30.0}
        self.assertEqual(ctl.heading(31.9, st), 1500.0)      # inside the band: stick centred
        self.assertEqual(ctl.heading(28.1, st), 1500.0)
        # outside it the band is subtracted: 25 deg off acts like 23 deg with no band
        self.assertAlmostEqual(ctl.heading(5.0, st),
                               OuterLoop(Gains(yaw_deadband_deg=0.0)).heading(7.0, st), places=9)

    def test_velocity_feedforward(self):
        # Drone exactly on a setpoint that moves at the drone's speed: no correction needed.
        ctl = OuterLoop(Gains())
        st = {'pos': (1, 1, 1), 'vel': (0.3, 0, 0), 'roll': 0, 'pitch': 0, 'yaw': 0}
        self.assertEqual(ctl.position((1, 1), st, vel_sp=(0.3, 0)), (0.0, 0.0))


class Frames(unittest.TestCase):
    def test_euler(self):
        r, p, y = bf_link.quat_to_euler_deg(math.cos(0.25), 0, 0, math.sin(0.25))   # 30 deg yaw
        self.assertAlmostEqual(y, math.degrees(0.5))
        r, p, y = bf_link.quat_to_euler_deg(math.cos(0.1), 0, math.sin(0.1), 0)     # +y rotation
        self.assertAlmostEqual(p, math.degrees(0.2))          # + pitch = nose down in FLU

    def test_closest_ahead(self):
        ranges = {'front': 1.0, 'left': 0.3, 'right': 2.0, 'back': 0.2, 'up': 0.1}
        self.assertEqual(closest_ahead(ranges, (1, 0)), 1.0)
        self.assertEqual(closest_ahead(ranges, (1, 1)), 0.3)
        self.assertEqual(closest_ahead(ranges, (-1, 0)), 0.2)


class Model(unittest.TestCase):
    def setUp(self):
        self.model = ET.parse(SIM / 'models/msqto/model.sdf').getroot().find('model')
        self.params = json.loads((SIM / 'models/params.json').read_text())

    def test_mass_and_inertia(self):
        links = self.model.findall('link')
        self.assertAlmostEqual(sum(float(l.findtext('inertial/mass')) for l in links), 0.2)
        for link in links:
            d = [float(link.findtext(f'inertial/inertia/{k}')) for k in ('ixx', 'iyy', 'izz')]
            self.assertTrue(all(v > 0 for v in d))
            self.assertLessEqual(2 * max(d), sum(d) + 1e-12)     # triangle inequality of inertia

    def test_motors(self):
        motors = [p for p in self.model.findall('plugin') if p.get('name').endswith('MulticopterMotorModel')]
        self.assertEqual([int(p.findtext('actuator_number')) for p in motors], [0, 1, 2, 3])
        self.assertEqual([p.findtext('turningDirection') for p in motors], ['ccw', 'ccw', 'cw', 'cw'])
        for p in motors:
            thrust = float(p.findtext('motorConstant')) * float(p.findtext('maxRotVelocity')) ** 2
            self.assertAlmostEqual(thrust, self.params['max_thrust_per_rotor_n'])

    def test_bridge_first(self):
        first = self.model.findall('plugin')[0]
        self.assertEqual(first.get('filename'), 'MsqtoBetaflightBridge')
        self.assertEqual(first.findtext('enable_actuation'), 'true')

    def test_imu_sensor(self):
        imu = [s for s in self.model.findall('link/sensor') if s.get('type') == 'imu']
        self.assertEqual([s.findtext('topic') for s in imu], ['/msqto/imu'])

    def test_tof_sensors(self):
        sensors = [s for s in self.model.findall('link/sensor') if s.get('type') != 'imu']
        self.assertEqual(sorted(s.findtext('topic') for s in sensors),
                         sorted(f'/msqto/tof/{n}' for n in ('front', 'back', 'left', 'right', 'up', 'down')))
        for s in sensors:
            self.assertEqual(s.get('type'), 'gpu_lidar')

    def test_unique_sibling_names(self):
        for link in self.model.findall('link'):
            for tag in ('visual', 'collision', 'sensor'):
                names = [e.get('name') for e in link.findall(tag)]
                self.assertEqual(len(names), len(set(names)), f'{link.get("name")} {tag}')


class Worlds(unittest.TestCase):
    def test_worlds_include_model(self):
        for path in (SIM / 'worlds').glob('*.sdf'):
            world = ET.parse(path).getroot().find('world')
            self.assertIn('model://msqto', [i.findtext('uri') for i in world.findall('include')], path.name)

    def test_course_has_sensors_system(self):
        world = ET.parse(SIM / 'worlds/obstacle_course.sdf').getroot().find('world')
        self.assertIn('gz::sim::systems::Sensors', [p.get('name') for p in world.findall('plugin')])


class Planner(unittest.TestCase):
    WORLD = SIM / 'worlds/obstacle_course.sdf'

    def test_pose_composition(self):
        tunnel_roof = [o for o in planner.load_obstacles(self.WORLD) if o.name == 'tunnel/roof'][0]
        lo, hi = tunnel_roof.world_aabb()
        self.assertAlmostEqual(lo[2], 1.0)
        self.assertAlmostEqual((lo[0] + hi[0]) / 2, 4.65)

    def test_rotated_box(self):
        yawed = planner.Obstacle('b', 'box', planner.Pose(planner._rpy_matrix(0, 0, math.pi / 4)), (2, 0.2, 1))
        self.assertTrue(yawed.contains((0.6, 0.6, 0)))
        self.assertFalse(yawed.contains((0.6, -0.6, 0)))

    def test_course_path(self):
        grid, raw, wps = planner.plan(self.WORLD, (0, 0), (5.25, 0), 0.8)
        self.assertEqual(wps[0], (0, 0))
        self.assertEqual(wps[-1], (5.25, 0))
        for a, b in zip(wps, wps[1:]):
            self.assertTrue(grid.line_free(a, b))
        # Every point along the path keeps the clearance from every obstacle near flight height.
        obstacles = [o for o in planner.load_obstacles(self.WORLD) if o.world_aabb()[1][2] > 0.65]
        for x, y in raw:
            for o in obstacles:
                self.assertFalse(o.contains((x, y, 0.8), 0.185 - grid.res), o.name)
        # It has to pass through the tunnel (x 4.3..5.0, |y| < 0.5).
        self.assertTrue(any(4.3 < x < 5.0 and abs(y) < 0.5 for x, y in raw))

    def test_blocked_goal(self):
        with self.assertRaises(ValueError):
            planner.plan(self.WORLD, (0, 0), (1.2, -0.5), 0.8)        # inside partition A


class MspFraming(unittest.TestCase):
    def test_request_response(self):
        server = socket.socket()
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        port = server.getsockname()[1]

        def fake_betaflight():
            conn, _ = server.accept()
            assert conn.recv(6) == b'$M<\x00\x77\x77'           # MSP_BOXIDS request
            payload = bytes([0, 1, 2])                         # box id 0 (ARM) at bit 0
            ck = len(payload) ^ 0x77
            for b in payload:
                ck ^= b
            conn.sendall(b'junk$M>' + bytes([len(payload), 0x77]) + payload + bytes([ck]))
            conn.close()
        threading.Thread(target=fake_betaflight, daemon=True).start()
        msp = bf_link.Msp(port)
        self.assertEqual(msp.arm_bit(), 0)
        msp.close()
        server.close()


class NoisyPosition(unittest.TestCase):
    class FakeTruth:
        """Drone parked at (1, 2, 3); time advances 0.01 s per get()."""
        def __init__(self):
            self.t = 0.0

        def start(self):
            pass

        def get(self):
            self.t += 0.01
            return {'t': self.t, 'pos': (1.0, 2.0, 3.0), 'vel': (0.0, 0.0, 0.0)}, 0.0

    def test_no_error_model_is_exact(self):
        from msqto_sim.estimate import NoiseConfig, NoisyTruth
        src = NoisyTruth(NoiseConfig(0, 0, 0, 0, 0, 0.0), self.FakeTruth())
        st, age = src.get()
        self.assertEqual(st['pos'], (1.0, 2.0, 3.0))
        self.assertEqual(age, 0.0)

    def test_delay_and_drift(self):
        from msqto_sim.estimate import NoiseConfig, NoisyTruth
        src = NoisyTruth(NoiseConfig(noise_xy=0, noise_z=0, drift_xy=0.05, delay_s=0.1),
                         self.FakeTruth())
        for _ in range(3000):             # 30 s
            st, age = src.get()
        self.assertAlmostEqual(age, 0.1, places=6)
        self.assertEqual(src.true_state()['pos'], (1.0, 2.0, 3.0))
        self.assertGreater(math.dist(st['pos'][:2], (1.0, 2.0)), 0.005)   # it wandered
        self.assertAlmostEqual(st['pos'][2], 3.0)                         # no z drift

    def test_pause_between_reads(self):
        """Flight stops reading while it waits to arm; the next read must not be that old."""
        from msqto_sim.estimate import NoiseConfig, NoisyTruth
        truth = self.FakeTruth()
        src = NoisyTruth(NoiseConfig(delay_s=0.05), truth)
        for _ in range(10):
            src.get()
        truth.t += 3.0                    # 3 s without a read
        _, age = src.get()
        self.assertLess(age, 0.3)


class ObstacleDistance(unittest.TestCase):
    def test_box_and_cylinder(self):
        box = planner.Obstacle('b', 'box', planner.Pose(t=(1, 0, 0.5)), (0.2, 0.4, 1.0))
        self.assertAlmostEqual(box.distance((1.5, 0, 0.5)), 0.4)
        self.assertEqual(box.distance((1.0, 0.1, 0.5)), 0.0)
        cyl = planner.Obstacle('c', 'cylinder', planner.Pose(t=(0, 0, 0.5)), (0.1, 1.0))
        self.assertAlmostEqual(cyl.distance((0, 0.3, 0.5)), 0.2)

    def test_cone(self):
        """SDF cone: base radius 0.6 on the floor, tip at 1.6 m; also upside down (roll pi)."""
        cone = planner.Obstacle('k', 'cone', planner.Pose(t=(0, 0, 0.8)), (0.6, 1.6))
        for z, r in ((0.0, 0.6), (0.8, 0.3), (1.2, 0.15)):
            self.assertAlmostEqual(cone.raycast((-2, 0, z), (1, 0, 0)), 2 - r)   # horizontal ToF beam
        self.assertAlmostEqual(cone.raycast((0, 0, 3), (0, 0, -1)), 1.4)        # onto the tip
        self.assertIsNone(cone.raycast((-2, 0, 1.7), (1, 0, 0)))               # above the tip
        self.assertTrue(cone.contains((0.25, 0, 0.8)) and not cone.contains((0.35, 0, 0.8)))
        self.assertAlmostEqual(cone.distance((0, 0, 2.0)), 0.4)
        flipped = planner.Obstacle('k', 'cone', planner.Pose(planner._rpy_matrix(math.pi, 0, 0), (0, 0, 0.8)),
                                   (0.6, 1.6))
        self.assertAlmostEqual(flipped.raycast((-2, 0, 1.2), (1, 0, 0)), 2 - 0.45)
        # a beam tilted 20 deg up hits the upright cone further away than a level one
        up = (math.cos(math.radians(20)), 0, math.sin(math.radians(20)))
        self.assertGreater(cone.raycast((-1, 0, 0.8), up), cone.raycast((-1, 0, 0.8), (1, 0, 0)))

    def test_curved_world(self):
        kinds = [o.kind for o in planner.load_obstacles(SIM / 'worlds/curved.sdf')]
        self.assertEqual(kinds.count('cone'), 3)
        self.assertEqual(kinds.count('cylinder'), 3)


class Cascade(unittest.TestCase):
    def test_position_loop_is_velocity_loop_with_p_on_position(self):
        # position() = velocity() with v_cmd = vel_sp + kp_pos * error (below max_vel).
        st = {'pos': (0.2, 0.1, 1.0), 'vel': (0.05, -0.1, 0.0), 'roll': 0, 'pitch': 0, 'yaw': 40.0}
        g = Gains()
        a = OuterLoop(g).position((0.5, 0.0), st, vel_sp=(0.1, 0.0), acc_sp=(0.2, 0.0))
        b = OuterLoop(g).velocity((0.1 + g.kp_pos * 0.3, g.kp_pos * -0.1), st, (0.2, 0.0))
        self.assertAlmostEqual(a[0], b[0])
        self.assertAlmostEqual(a[1], b[1])

    def test_speed_limit_is_euclidean(self):
        st = {'pos': (0, 0, 1), 'vel': (0, 0, 0), 'roll': 0, 'pitch': 0, 'yaw': 0}
        ctl = OuterLoop(Gains(max_vel=0.5))
        ctl.position((10.0, 10.0), st)
        self.assertAlmostEqual(math.hypot(*ctl.vel_cmd), 0.5)


    def test_yaw_rate_feedforward(self):
        # On heading, a feed-forward turn rate alone sets the yaw stick (deg/s -> stick).
        RC_MID = bf_link.RC_MID
        st = {'pos': (0, 0, 1), 'vel': (0, 0, 0), 'roll': 0, 'pitch': 0, 'yaw': 30.0}
        ctl = OuterLoop(Gains())
        self.assertAlmostEqual(ctl.heading(30.0, st), RC_MID)
        self.assertAlmostEqual(ctl.heading(30.0, st, rate_ff=34.0), RC_MID - rate_to_deflection(34.0) * 500)
        self.assertAlmostEqual(ctl.heading(30.0, st, rate_ff=500.0), ctl.heading(30.0, st, rate_ff=60.0))


class Guidance(unittest.TestCase):
    def test_turn_speed(self):
        from msqto_sim.guidance import WaypointFollower
        f = WaypointFollower([(0, 0, 1), (1, 0, 1), (2, 0, 1), (2, 1, 1), (1, 1, 1)], speed=0.4)
        self.assertAlmostEqual(f.turn_speed(1), 0.4)      # straight on
        self.assertAlmostEqual(f.turn_speed(2), 0.2)      # 90 deg
        self.assertAlmostEqual(f.turn_speed(4), 0.0)      # last waypoint: stop

    def test_switches_inside_accept_radius(self):
        from msqto_sim.guidance import WaypointFollower
        f = WaypointFollower([(1, 0, 1), (2, 0, 1)], accept_radius=0.1)
        self.assertEqual(f.step((0.5, 0, 1), 0.0, 0.02).index, 0)
        self.assertEqual(f.step((0.95, 0, 1), 0.0, 0.02).index, 1)


class DryRun(unittest.TestCase):
    """Flight.follow_smooth() end to end against tools/dry_run.py's simple drone."""

    def fly(self, waypoints, **cfg):
        import csv as csv_mod
        import importlib
        import tempfile
        sys.path.insert(0, str(SIM / 'tools'))
        import dry_run
        from msqto_sim import flight
        importlib.reload(flight)
        dry_run.install()
        with tempfile.TemporaryDirectory() as tmp:
            fl = flight.Flight(cfg=flight.FlightConfig(log_dir=Path(tmp), **cfg))
            fl.preflight()
            path = fl.open_log('test')
            fl.arm()
            fl.takeoff(waypoints[0][2])
            home = fl.home
            wps = [(home[0] + x, home[1] + y, h) for x, y, h in waypoints]
            closest = fl.follow_smooth(wps, hold=0.5)
            fl.land()
            fl.close_log()
            with open(path, newline="") as f:
                rows = list(csv_mod.DictReader(f))
        dry_run.uninstall()                            # undo the patches for other tests
        return closest, rows

    def test_helix_without_stopping(self):
        helix = [(float(r['x']), float(r['y']), float(r['z']) + 0.3)
                 for r in __import__('csv').DictReader(open(SIM / 'missions/helix.csv'))]
        closest, rows = self.fly(helix)
        self.assertLess(max(closest), 0.06)
        mid = [math.hypot(float(r['vx']), float(r['vy'])) for r in rows
               if r['phase'].startswith('waypoint') and 10 <= int(r['phase'].split()[1].split('/')[0]) <= 90]
        self.assertGreater(min(mid), 0.15)            # never stops between waypoints

    def test_helix_facing_the_path(self):
        # --yaw-mode face: the nose follows the direction of travel round the helix,
        # thanks to the yaw-rate feed-forward (P only: ~17 deg behind).
        sys.path.insert(0, str(SIM / 'tools'))
        import waypoint_error as we
        helix = [(float(r['x']), float(r['y']), float(r['z']) + 0.3)
                 for r in __import__('csv').DictReader(open(SIM / 'missions/helix.csv'))]
        closest, rows = self.fly(helix, yaw_mode='face')
        self.assertLess(max(closest), 0.06)
        err = sorted(abs(we.wrap(y - tr)) for _, tr, y, _ in we.travel_heading(rows))
        self.assertLess(err[len(err) // 2], 3.0)              # median nose error, deg
        self.assertLess(err[int(0.9 * len(err))], 5.0)

    def test_square_facing_the_path(self):
        closest, rows = self.fly([(1, 0, 1), (1, 1, 1), (0, 1, 1), (0, 0, 1)], yaw_mode='face')
        self.assertLess(max(closest), 0.08)
        self.assertGreater(max(abs(float(r['yaw_deg'])) for r in rows), 80)   # it turned


class ToFEstimation(unittest.TestCase):
    """msqto_sim.tof_estimate against tools/dry_run.py's ray-cast ToF sensors."""

    def setUp(self):
        sys.path.insert(0, str(SIM / 'tools'))
        import dry_run
        self.dry_run = dry_run

    def tearDown(self):
        self.dry_run.uninstall()

    def test_walls_at_take_off(self):
        # Drone on the floor 10 cm left of the corridor's centre line.
        from msqto_sim.tof_estimate import ToFEstimator
        drone = self.dry_run.install(SIM / 'worlds/corridor.sdf')
        drone.p[1] = 0.10
        est = ToFEstimator(self.dry_run.SimToF(drone, SIM / 'worlds/corridor.sdf'), imu=drone)
        st, _ = est.get()
        self.assertAlmostEqual(st['pos'][0], 0.0, places=3)           # x = 0 at take-off
        self.assertAlmostEqual(st['pos'][1], 0.10, delta=0.01)        # y from the centre line
        self.assertAlmostEqual(st['pos'][2], 0.029, delta=0.01)
        walls = sorted((a, round(c, 1)) for _, a, c in est.walls())
        # floor, back wall 0.5 m behind, side walls at +-0.5: and no phantom wall ahead
        self.assertEqual(walls, [('x', -0.5), ('y', -0.5), ('y', 0.5), ('z', 0.0)])

    def fly_corridor(self, yaw_error_deg=0.0, world='corridor', laps=None, **cfg):
        import csv as csv_mod
        import tempfile
        from msqto_sim import flight, tof
        from msqto_sim.tof_estimate import ToFEstimator
        mission = SIM / f'missions/{world}.json'
        world = SIM / f'worlds/{world}.sdf'
        drone = self.dry_run.install(world)

        class Imu:                         # the IMU's heading can be off by a few degrees
            def start(self):
                pass

            def get(self):
                st, age = drone.get()
                return dict(st, yaw=st['yaw'] + yaw_error_deg), age

        tof_array = tof.ToFArray()
        from msqto_sim.tof_estimate import ToFEstimatorConfig
        est = ToFEstimator(tof_array, imu=Imu(), cfg=ToFEstimatorConfig(**cfg))
        est.true_state = lambda: drone.get()[0]
        spec = json.loads(mission.read_text())
        if laps:
            spec['waypoints'] = spec['waypoints'][:laps]
        with tempfile.TemporaryDirectory() as tmp:
            fl = flight.Flight(cfg=flight.FlightConfig(log_dir=Path(tmp)), tof=tof_array, source=est)
            fl.preflight()
            path = fl.open_log('test')
            fl.arm()
            fl.takeoff(spec['height_m'])
            fl.follow([(w[0], w[1], w[2] if len(w) == 3 else spec['height_m']) for w in spec['waypoints']], hold=0.5)
            fl.land()
            fl.close_log()
            with open(path, newline='') as f:
                rows = [r for r in csv_mod.DictReader(f) if r['phase'] not in ('takeoff', 'land')]
        err = [math.dist([float(r[k]) for k in 'xyz'], [float(r['true_' + k]) for k in 'xyz']) for r in rows]
        wall_gap = min(0.5 - abs(float(r['true_y'])) for r in rows)
        return math.sqrt(sum(e * e for e in err) / len(err)), max(err), wall_gap

    def test_corridor_on_tof_only(self):
        rms, worst, gap = self.fly_corridor()
        self.assertLess(rms, 0.03)
        self.assertLess(worst, 0.08)
        self.assertGreater(gap, 0.25)      # never strayed towards a side wall

    def test_curved_world_scan_odometry(self):
        # Cylinders, cones and a curved wall (archive/docs/9_curved_world.md). With 0.5 s holds the
        # drone spends ~15 s in the curve with no flat wall; the wall estimator alone drifts
        # ~1.5 m there and hits the wall. Scan-to-scan odometry uses the curved surfaces.
        rms, worst, _ = self.fly_corridor(world='curved', laps=7, scan_odom=True)
        self.assertLess(rms, 0.25)
        self.assertLess(worst, 0.45)

    def test_corridor_with_yaw_error(self):
        # 3 deg of heading error: no phantom walls, the estimate stays within a few cm.
        rms, worst, gap = self.fly_corridor(yaw_error_deg=3.0)
        self.assertLess(rms, 0.04)
        self.assertLess(worst, 0.10)


class RayCast(unittest.TestCase):
    def test_box_and_cylinder(self):
        box = planner.Obstacle('b', 'box', planner.Pose(t=(2, 0, 0.5)), (0.2, 1.0, 1.0))
        self.assertAlmostEqual(box.raycast((0, 0, 0.5), (1, 0, 0)), 1.9)
        self.assertIsNone(box.raycast((0, 0, 0.5), (-1, 0, 0)))
        self.assertIsNone(box.raycast((0, 0, 2.0), (1, 0, 0)))          # passes over it
        cyl = planner.Obstacle('c', 'cylinder', planner.Pose(t=(0, 3, 0.5)), (0.5, 1.0))
        self.assertAlmostEqual(cyl.raycast((0, 0, 0.5), (0, 1, 0)), 2.5)
        self.assertAlmostEqual(cyl.raycast((0, 3, 2.0), (0, 0, -1)), 1.0)  # top cap

    def test_tof_prediction(self):
        from msqto_sim import tof_model
        wall = planner.Obstacle('w', 'box', planner.Pose(t=(1.5, 0, 1.0)), (0.1, 4.0, 2.0))
        # 4 x 4 zones: no ray points straight ahead; the nearest zones are 7.5 deg off in
        # both directions, so a flat surface at distance D reads D / cos^2(7.5 deg).
        k = math.cos(math.radians(7.5)) ** 2
        r = tof_model.predict([wall], (0, 0, 0.8), 0, 0, 0)
        self.assertAlmostEqual(r['front'], (1.45 - 0.036) / k, places=3)   # sensor 3.6 cm forward
        self.assertAlmostEqual(r['down'], (0.8 - 0.030) / k, places=3)
        self.assertEqual(r['up'], math.inf)
        r = tof_model.predict([wall], (0, 0, 0.8), 0, 0, 90)              # turned left: wall on the right
        self.assertAlmostEqual(r['right'], (1.45 - 0.022) / k, places=3)


class WaypointFiles(unittest.TestCase):
    def test_missions_load(self):
        sys.argv = ['fly.py']
        import fly
        for path in [*(SIM / 'missions').glob('*.json'), *(SIM / 'missions').glob('*.csv')]:
            frame, points, hold = fly.load_waypoints(path)
            self.assertIn(frame, ('world', 'start'))
            self.assertTrue(all(len(p) == 3 for p in points), path.name)


if __name__ == '__main__':
    unittest.main()
