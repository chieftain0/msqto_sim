"""Smooth waypoint following: fly through waypoints without stopping at each one.

Flight.go_to() stops at every waypoint. WaypointFollower keeps one waypoint ACTIVE and
makes the next one active as soon as the drone is within `accept_radius` of it
(Euclidean distance in 3-D), or has flown past it. The drone keeps its speed through
each waypoint, slowing only as much as the turn onto the next leg needs.

Each control step (`step()`):

  1. position error  e = active waypoint - drone (3-D), distance d = |e|
     d < accept_radius, or the drone is already nearer the next leg than this one
     (it passed the waypoint without coming that close) -> next waypoint is active
  2. steering point: project the drone onto the active leg (previous waypoint -> active
     waypoint) and walk `lookahead` metres further along the path, across waypoints if
     needed ("pure pursuit"). Fly towards that point. It slides smoothly along the
     path, so the direction of flight turns gradually instead of jumping each time the
     active waypoint switches, and the drone is pulled back onto the line between
     waypoints if it drifts off.
  3. speed:
       intermediate waypoint: cruise speed, but slow enough to reach `v_turn` by the
                              time d = accept_radius (v^2 = v_turn^2 + 2 a (d - R))
                              v_turn = speed * (1 + cos(turn angle)) / 2:
                              straight on = full speed, 90 deg = half, U-turn = stop
       last waypoint:         min(speed, sqrt(2 a d), kp_pos * d): brake, then settle
  4. velocity command = speed towards the steering point, changed by at most
     `accel` * dt per step. The acceleration feed-forward is that change per step,
     low-pass filtered (time constant `ff_tau`): unfiltered, every small step in the
     command (e.g. the speed limit changing at a switch) became a brief tilt spike.
  5. heading: 'fixed' keeps the take-off heading; 'face' points the nose at the
     steering point, i.e. along the path, the way the drone is about to fly (not at the
     active waypoint itself: that direction jumps each time the waypoint switches).
     The rate at which this heading turns (low-pass filtered, time constant `ff_tau`)
     is returned as a yaw-rate feed-forward, so the yaw loop turns with the path instead
     of lagging behind it. If the heading is more than `yaw_tol_deg` off, the speed is
     scaled by cos(heading error) so the drone turns before it flies sideways.

The velocity command goes to OuterLoop.velocity() (velocity loop + attitude); there is
no separate position loop while following: steps 1-3 are the position controller. Pure maths with no I/O, so tests/test_offline.py can fly it in a simple
simulated drone.
"""
import math
from dataclasses import dataclass


@dataclass
class Command:
    vel: tuple          # (vx, vy, vz) world m/s
    acc: tuple          # (ax, ay) world m/s^2, feed-forward
    yaw: float          # heading setpoint, deg
    yaw_rate: float     # how fast the heading setpoint is turning, deg/s (+ = CCW), feed-forward
    index: int          # active waypoint
    dist: float         # Euclidean distance drone -> active waypoint (m)
    done: bool          # last waypoint reached (within final_radius)


class WaypointFollower:
    def __init__(self, waypoints, speed=0.3, accel=0.5, accept_radius=0.08, kp_pos=0.75,
                 final_radius=0.03, yaw_mode='fixed', yaw_tol_deg=10.0, yaw0=0.0, lookahead=0.15,
                 ff_tau=0.3):
        if yaw_mode not in ('fixed', 'face'):
            raise ValueError(f"yaw_mode must be 'fixed' or 'face', not {yaw_mode!r}")
        self.wps = [tuple(map(float, w)) for w in waypoints]
        self.speed, self.accel, self.radius = speed, accel, accept_radius
        self.kp_pos, self.final_radius, self.lookahead = kp_pos, final_radius, lookahead
        self.ff_tau = ff_tau
        self.acc = (0.0, 0.0)               # filtered acceleration feed-forward
        self.yaw_mode, self.yaw_tol, self.yaw_sp = yaw_mode, yaw_tol_deg, yaw0
        self.yaw_rate = 0.0                 # filtered turn rate of yaw_sp, deg/s
        self.max_yaw_rate = 60.0            # = control.Gains.max_yaw_rate
        self.index = 0
        self.v = (0.0, 0.0, 0.0)            # last velocity command
        self.origin = None                  # where the first leg starts (drone position)

    def start(self, vel=(0.0, 0.0, 0.0), pos=None):
        """Begin from the drone's current velocity (so the first command does not jump)
        and position (the start of the first leg)."""
        self.v = tuple(vel)
        self.origin = tuple(pos) if pos is not None else None

    def leg_start(self, i):
        return self.wps[i - 1] if i > 0 else (self.origin or self.wps[0])

    def project(self, pos, i):
        """(distance, nearest point) from pos to leg i (leg_start(i) -> waypoint i)."""
        a, b = self.leg_start(i), self.wps[i]
        ab = [b[k] - a[k] for k in range(3)]
        n2 = sum(v * v for v in ab)
        u = 0.0 if n2 < 1e-12 else max(0.0, min(1.0, sum((pos[k] - a[k]) * ab[k] for k in range(3)) / n2))
        q = [a[k] + u * ab[k] for k in range(3)]
        return math.dist(pos, q), q

    def nearest_leg(self, pos):
        """The leg (previous, active or next) nearest to the drone: (leg index, nearest point).
        Looking at the previous leg keeps the steering point from jumping forward at the
        moment the active waypoint switches (the drone is still accept_radius short of
        the old waypoint then); looking at the next leg notices a drone that has passed
        the active waypoint without coming within accept_radius of it."""
        best = None
        for i in range(max(0, self.index - 1), min(len(self.wps), self.index + 2)):
            d, q = self.project(pos, i)
            if best is None or d < best[0] - 1e-9:
                best = (d, i, q)
        return best[1], best[2]

    def steering_point(self, pos):
        """`lookahead` metres along the path beyond the drone's nearest point on it."""
        i, here = self.nearest_leg(pos)
        left = self.lookahead
        while True:
            seg = math.dist(here, self.wps[i])
            if seg >= left or i == len(self.wps) - 1:
                f = min(1.0, left / seg) if seg > 1e-12 else 0.0
                return [here[k] + f * (self.wps[i][k] - here[k]) for k in range(3)]
            left -= seg
            here, i = list(self.wps[i]), i + 1

    def turn_speed(self, i):
        """Speed at which to pass waypoint i, from the angle between its two legs."""
        if i + 1 >= len(self.wps):
            return 0.0
        a, b, c = self.leg_start(i), self.wps[i], self.wps[i + 1]
        u = [b[k] - a[k] for k in range(3)]
        w = [c[k] - b[k] for k in range(3)]
        nu, nw = math.hypot(*u), math.hypot(*w)
        if nu < 1e-9 or nw < 1e-9:
            return self.speed
        cos_turn = sum(u[k] * w[k] for k in range(3)) / (nu * nw)
        return self.speed * (1.0 + cos_turn) / 2.0

    def step(self, pos, yaw_deg, dt):
        """pos: drone (x, y, height above floor). Returns a Command."""
        if self.origin is None:            # start() without a position: first leg starts here
            self.origin = tuple(pos)
        last = len(self.wps) - 1
        while True:
            e = [self.wps[self.index][k] - pos[k] for k in range(3)]
            d = math.hypot(*e)
            if self.index < last and (d < self.radius or self.nearest_leg(pos)[0] > self.index):
                self.index += 1
            else:
                break
        final = self.index == last

        if final:
            speed = min(self.speed, math.sqrt(2 * self.accel * d), self.kp_pos * d)
        else:
            v_turn = self.turn_speed(self.index)
            speed = min(self.speed, math.sqrt(v_turn ** 2 + 2 * self.accel * max(0.0, d - self.radius)))

        # Direction: towards the steering point; the last few cm straight at the last waypoint.
        aim = self.steering_point(pos) if not (final and d < self.lookahead) else self.wps[last]
        g = [aim[k] - pos[k] for k in range(3)]
        dist_aim = math.hypot(*g)

        # Heading.
        k = min(1.0, dt / self.ff_tau)
        if self.yaw_mode == 'face':
            hx, hy = (g[0], g[1]) if math.hypot(g[0], g[1]) > 0.02 else (self.v[0], self.v[1])
            turned = 0.0
            if math.hypot(hx, hy) > 0.02:
                new_sp = math.degrees(math.atan2(hy, hx))
                turned = (new_sp - self.yaw_sp + 180.0) % 360.0 - 180.0
                self.yaw_sp = new_sp
            rate = max(-self.max_yaw_rate, min(self.max_yaw_rate, turned / dt))
            self.yaw_rate += (rate - self.yaw_rate) * k
            yaw_err = abs((self.yaw_sp - yaw_deg + 180.0) % 360.0 - 180.0)
            if yaw_err > self.yaw_tol:
                speed *= max(0.0, math.cos(math.radians(yaw_err)))

        want = [speed * g[k] / dist_aim for k in range(3)] if dist_aim > 1e-9 else [0.0, 0.0, 0.0]
        dv = [want[k] - self.v[k] for k in range(3)]
        n = math.hypot(*dv)
        step_max = self.accel * dt
        if n > step_max:
            dv = [x * step_max / n for x in dv]
        new = tuple(self.v[i] + dv[i] for i in range(3))
        self.acc = tuple(self.acc[i] + (dv[i] / dt - self.acc[i]) * k for i in range(2))
        self.v = new
        return Command(new, self.acc, self.yaw_sp, self.yaw_rate, self.index, d,
                       final and d < self.final_radius)
