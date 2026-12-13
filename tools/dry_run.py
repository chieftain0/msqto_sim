#!/usr/bin/env python3
"""Dry run: fly a mission through the real fly.py / Flight code against a SIMPLE
simulated drone, with no Betaflight and no Gazebo. Runs faster than real time on any
computer (Mac included) and writes the same CSV log as a real run.

  python3 tools/dry_run.py waypoints missions/helix.csv --z-offset 0.3 --smooth
  python3 tools/dry_run.py waypoints missions/square.json --yaw-mode face
  python3 tools/dry_run.py waypoints missions/corridor.json --estimator tof --world worlds/corridor.sdf
  python3 tools/dry_run.py waypoints missions/loop.json --estimator tof --world worlds/loop.sdf
  (any fly.py mission and options; logs go to logs/ as usual)

The drone model is deliberately crude: a point mass that tilts towards the commanded
angle with a 0.08 s lag (standing in for Betaflight's ANGLE mode), thrust proportional
to throttle (hover at 1640 us), linear drag, and the same stick/rate maps as the real
Betaflight config. Use it to check that a mission, a guidance change or a plot works
before spending time in Gazebo. Its numbers are NOT predictions of the Gazebo results:
in particular its height response is cruder than Gazebo's (it overshoots take-off by
~15 cm).

ToF sensors are simulated by ray-casting the world file given with --world (default
worlds/obstacle_course.sdf) with tof_model.predict(): 4 x 4 zones, 30 Hz, 1 cm noise,
like Gazebo's gpu_lidar. Not modelled: the sensor reading the floor from below when the
drone stands on it, rendering artefacts, and timing jitter.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from msqto_sim import flight as flight_mod  # noqa: E402
from msqto_sim.control import RATE_CENTER_DPS, RATE_MAX_DPS  # noqa: E402

G = 9.81
HOVER_US = 1640.0       # throttle that holds height in this model (= Gains.hover)
ATT_TAU = 0.08          # s, how fast the tilt follows the command
DRAG = 0.15             # 1/s, linear drag on velocity
PHYSICS_DT = 0.005      # s, physics steps per control step: 4


class SimDrone:
    """State in the same form as bf_link.GroundTruth.get() returns it."""

    def __init__(self, rc, z0=0.029):
        self.rc, self.z0 = rc, z0
        self.p, self.v = [0.0, 0.0, z0], [0.0, 0.0, 0.0]
        self.roll = self.pitch = self.yaw = 0.0
        self.t = 0.0

    # GroundTruth interface
    def start(self):
        pass

    def get(self):
        return {'t': self.t, 'pos': tuple(self.p), 'vel': tuple(self.v), 'rates': (0.0, 0.0, 0.0),
                'roll': self.roll, 'pitch': self.pitch, 'yaw': self.yaw}, 0.0

    def advance(self, seconds):
        roll_us, pitch_us, thr_us, yaw_us = self.rc.snapshot()[:4]
        armed = self.rc.get('arm') > 1500
        roll_cmd, pitch_cmd = stick_to_angle(roll_us), stick_to_angle(pitch_us)
        x = (yaw_us - 1500) / 500.0                       # yaw stick right = clockwise
        yaw_rate = -(RATE_CENTER_DPS * x + (RATE_MAX_DPS - RATE_CENTER_DPS) * x * abs(x))
        steps = max(1, round(seconds / PHYSICS_DT))
        dt = seconds / steps
        for _ in range(steps):
            self.roll += (roll_cmd - self.roll) * dt / ATT_TAU
            self.pitch += (pitch_cmd - self.pitch) * dt / ATT_TAU
            self.yaw = (self.yaw + yaw_rate * dt + 180.0) % 360.0 - 180.0
            r, pt, y = (math.radians(a) for a in (self.roll, self.pitch, self.yaw))
            thrust = G * max(0.0, thr_us - 1000) / (HOVER_US - 1000) if armed else 0.0
            fwd, left = thrust * math.sin(pt), -thrust * math.sin(r)
            acc = [fwd * math.cos(y) - left * math.sin(y) - DRAG * self.v[0],
                   fwd * math.sin(y) + left * math.cos(y) - DRAG * self.v[1],
                   thrust * math.cos(r) * math.cos(pt) - G]
            for i in range(3):
                self.v[i] += acc[i] * dt
                self.p[i] += self.v[i] * dt
            if self.p[2] <= self.z0:                       # floor
                self.p[2] = self.z0
                self.v = [0.0, 0.0, max(0.0, self.v[2])]
        self.t += seconds


def stick_to_angle(us):
    """Inverse of control.angle_to_stick (Betaflight ANGLE mode, ACTUAL rates)."""
    from msqto_sim.control import ANGLE_LIMIT_DEG
    x = (us - 1500) / 500.0
    rate = RATE_CENTER_DPS * x + (RATE_MAX_DPS - RATE_CENTER_DPS) * x * abs(x)
    return ANGLE_LIMIT_DEG * rate / RATE_MAX_DPS


class SimToF:
    """Stands in for tof.ToFArray: zone ranges ray-cast from the drone's true pose."""

    def __init__(self, drone, world, rate_hz=30.0, noise=0.01, seed=3):
        import random
        from msqto_sim import planner, tof_model
        self.drone, self.model = drone, tof_model
        self.obstacles = [o for o in planner.load_obstacles(world) if not o.name.startswith('ground/')]
        self.period, self.noise = 1.0 / rate_hz, noise
        self.rng = random.Random(seed)
        self.count, self.next_t, self.zones = 0, 0.0, {}

    def _update(self):
        if self.drone.t + 1e-9 < self.next_t:
            return
        self.next_t = self.drone.t + self.period
        d = self.drone
        exact = self.model.predict(self.obstacles, d.p, d.roll, d.pitch, d.yaw, zones=True)
        lo, hi = self.model.PARAMS['min_range_m'], self.model.PARAMS['max_range_m']
        self.zones = {}
        for name, ranges in exact.items():
            noisy = []
            for r in ranges:
                if math.isfinite(r):
                    r += self.rng.gauss(0.0, self.noise)
                    r = -math.inf if r < lo else (math.inf if r > hi else r)
                noisy.append(r)
            self.zones[name] = noisy
        self.count += 1

    def frames(self, max_age=0.5):
        self._update()
        return {n: (self.count, list(z)) for n, z in self.zones.items()}

    def ranges(self, max_age=0.5):
        self._update()
        return {n: (0.0 if min(z) == -math.inf else min(z)) for n, z in self.zones.items()}

    def zone_grid(self, name):
        z = self.frames().get(name)
        n = self.model.PARAMS['zones_per_side']
        return [z[1][r * n:(r + 1) * n] for r in range(n)] if z else None

    def wait(self, timeout=5.0):
        return bool(self.frames())


class SimClock:
    """Replaces the `time` module inside flight.py: sleeping advances the simulation."""

    def __init__(self, drone):
        self.drone, self.now = drone, 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        if seconds > 0:
            self.drone.advance(seconds)
            self.now += seconds

    @staticmethod
    def strftime(fmt):
        import time
        return time.strftime(fmt)


class FakeMonitor:
    """Stands in for bf_link.BetaflightMonitor: armed follows the arm switch."""

    def __init__(self, rc, drone):
        self.rc, self.drone, self.ok = rc, drone, True

    def start(self):
        pass

    @property
    def armed(self):
        return self.rc.get('arm') > 1500

    roll = property(lambda self: self.drone.roll)
    pitch = property(lambda self: self.drone.pitch)
    yaw = property(lambda self: self.drone.yaw)


class OfflineRc:
    """RcSender without the network thread."""

    def __init__(self):
        from msqto_sim.bf_link import RcSender
        self._rc = RcSender.__new__(RcSender)
        import threading
        self._rc.lock = threading.Lock()
        self._rc.ch = [1500, 1500, 1000, 1500] + [1000] * 12
        self.set, self.get, self.snapshot = self._rc.set, self._rc.get, self._rc.snapshot

    def start(self):
        pass

    def kill(self):
        self.set(throttle=1000, roll=1500, pitch=1500, yaw=1500, arm=1000)


def install(world=None):
    """Patch msqto_sim so Flight() runs against the simulated drone (and its ToF sensors,
    ray-cast in `world`). Returns the drone."""
    from msqto_sim import bf_link, tof
    rc = OfflineRc()
    drone = SimDrone(rc)
    clock = SimClock(drone)
    flight_mod.time = clock
    flight_mod.RcSender = lambda: rc
    flight_mod.GroundTruth = lambda: drone
    mon = FakeMonitor(rc, drone)
    flight_mod.BetaflightMonitor = type('FakeMonitorClass', (), {'shared': staticmethod(lambda period=None: mon)})
    _ORIGINAL.setdefault('GroundTruth', bf_link.GroundTruth)
    _ORIGINAL.setdefault('ToFArray', tof.ToFArray)
    bf_link.GroundTruth = lambda: drone                # used by estimators built outside Flight
    world = world or Path(__file__).resolve().parent.parent / 'worlds/obstacle_course.sdf'
    tof.ToFArray = lambda: SimToF(drone, world)
    return drone


_ORIGINAL = {}


def uninstall():
    """Undo install() (tests): reload msqto_sim.flight and restore the patched classes."""
    import importlib
    from msqto_sim import bf_link, tof
    importlib.reload(flight_mod)
    if _ORIGINAL:
        bf_link.GroundTruth, tof.ToFArray = _ORIGINAL['GroundTruth'], _ORIGINAL['ToFArray']


def main():
    world = sys.argv[sys.argv.index('--world') + 1] if '--world' in sys.argv else None
    install(world)
    import fly
    print('[dry run] simple simulated drone, no Betaflight/Gazebo; not a prediction of Gazebo results')
    fly.main()


if __name__ == '__main__':
    main()
