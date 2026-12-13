"""Wall-following exploration: port of NanoSLAM exploration.c (by Carl Friess,
"Fully Onboard SLAM for Distributed Mapping with a Swarm of Nano-Drones", 2023).

The drone does not navigate on its (drifting) position: it flies along a corridor
using the four ToF distances directly, kept in the middle (or at EXP_WALL_DIST from a
single wall), and turns when the wall ahead is within EXP_WALL_DIST, preferring
left, then back, then right. So odometry drift cannot steer it into a wall; SLAM only
has to fix the position estimate and the map.

Velocities are in the frame the estimator thinks is the drone's (yaw held at 0, so it
is the body frame), as on the Crazyflie.
"""
import math

from .. import tof_model

WALL_DIST = 0.5            # m
ACCELERATION = 0.25        # m/s^2
LAT_GAIN = 0.5             # (m/s) per m of off-centre
SLOW_DOWN_DIST = 0.75      # m

FRONT, BACK, LEFT, RIGHT = 'front', 'back', 'left', 'right'
PRIORITY = (LEFT, BACK, RIGHT, FRONT)
AXIS = {FRONT: 'x', BACK: 'x', LEFT: 'y', RIGHT: 'y'}
SIGN = {FRONT: 1, BACK: -1, LEFT: 1, RIGHT: -1}


def centre_distance(ranges, n):
    """Median of the central 2 x 2 zones (get_dist() in the original), or inf."""
    lo = n // 2 - 1
    vals = sorted(r for row in (lo, lo + 1) for col in (lo, lo + 1)
                  if math.isfinite(r := ranges[row * n + col]) and r > 0)
    if not vals:
        return math.inf
    m = len(vals)
    return vals[m // 2] if m % 2 else 0.5 * (vals[m // 2] + vals[m // 2 - 1])


class Explorer:
    def __init__(self, zones_per_side, speed=0.4):
        self.n, self.speed = zones_per_side, speed
        self.dir = FRONT
        self.v = {'x': 0.0, 'y': 0.0}
        # sensor distance from the drone's centre (the original adds 2 / 2.5 cm)
        self.offset = {k: math.hypot(*tof_model.SENSORS[k][0][:2]) for k in (FRONT, BACK, LEFT, RIGHT)}

    def _primary(self, d, target, dt):
        if d <= SLOW_DOWN_DIST:
            target = (d / SLOW_DOWN_DIST + 0.1) * target
        axis = AXIS[self.dir]
        step = ACCELERATION * dt
        self.v[axis] = max(self.v[axis] - step, min(self.v[axis] + step, target))

    @staticmethod
    def _secondary(d1, d2):
        width = d1 + d2
        if width < 3 * WALL_DIST:
            return (d1 - 0.5 * width) * LAT_GAIN
        if d2 < 2 * WALL_DIST:
            return (WALL_DIST - d2) * LAT_GAIN
        if d1 < 2 * WALL_DIST:
            return (d1 - WALL_DIST) * LAT_GAIN
        return 0.0

    def stop(self):
        self.v = {'x': 0.0, 'y': 0.0}

    def step(self, zones, dt):
        """zones: {sensor: [n*n ranges]}. Returns (vx, vy) to fly, or None at a dead end."""
        d = {k: centre_distance(zones[k], self.n) + self.offset[k] for k in (FRONT, BACK, LEFT, RIGHT)}
        to_corner = d[self.dir] - WALL_DIST
        if to_corner <= 0:
            across = (LEFT, RIGHT) if AXIS[self.dir] == 'x' else (FRONT, BACK)
            if all(d[k] < 2 * WALL_DIST for k in across):
                return None                                   # dead end
            for nxt in PRIORITY:
                if AXIS[nxt] == AXIS[self.dir]:
                    continue
                if d[nxt] >= 2 * WALL_DIST:
                    self.dir = nxt
                    break
            self.stop()
            to_corner = d[self.dir] - WALL_DIST
        self._primary(to_corner, SIGN[self.dir] * self.speed, dt)
        if AXIS[self.dir] == 'x':
            self.v['y'] = self._secondary(d[LEFT], d[RIGHT])
        else:
            self.v['x'] = self._secondary(d[FRONT], d[BACK])
        return self.v['x'], self.v['y']
