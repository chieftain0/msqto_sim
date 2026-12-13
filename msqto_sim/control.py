"""Outer-loop control: turns position/height/heading errors into RC stick values.

Betaflight (inner loop, ~1-8 kHz) holds the ATTITUDE we ask for in ANGLE mode.
This outer loop (50 Hz) decides which attitude and throttle to ask for. Horizontally it
is a cascade of three loops, each feeding the next:

  position loop   position error (m)      --P-->   velocity command (m/s), speed-limited
  velocity loop   velocity error (m/s)    --PI-->  acceleration command (m/s^2)
  attitude        acceleration            --atan-> tilt angle --> roll/pitch sticks;
                  Betaflight's ANGLE mode then holds that tilt (its own angle + rate loops)

  height error  --PID-->  throttle stick        (more throttle = climb)
  heading error  --P-->   yaw-rate (+ feed-forward turn rate) --> yaw stick

`position()` runs all three. `velocity()` starts at the velocity loop, for guidance laws
that compute their own velocity command (guidance.WaypointFollower).

All positions are in the ENU world frame (x east/forward, y north/left, z up).
"""
import math
from dataclasses import dataclass

from .bf_link import RC_LOW, RC_MID

G = 9.81

# Betaflight config (betaflight/eeprom.bin): ANGLE mode angle_limit 60 deg and ACTUAL
# rates with expo 0 on all axes (rc_rate 7 -> 70 deg/s centre, srate 67 -> 670 deg/s max):
#   rate(x) = CENTER*x + (MAX-CENTER)*x*|x|   (deg/s, x = stick deflection -1..1)
# In ANGLE mode the target angle is ANGLE_LIMIT * rate(x) / MAX, so angle is NOT linear
# in stick. Change these if you change rates or angle_limit in Betaflight.
ANGLE_LIMIT_DEG = 60.0
RATE_CENTER_DPS = 70.0
RATE_MAX_DPS = 670.0


def rate_to_deflection(rate_dps):
    """Invert the ACTUAL-rates curve: stick deflection x (-1..1) that gives rate_dps."""
    a = RATE_MAX_DPS - RATE_CENTER_DPS
    r = min(abs(rate_dps), RATE_MAX_DPS)
    x = (-RATE_CENTER_DPS + math.sqrt(RATE_CENTER_DPS ** 2 + 4 * a * r)) / (2 * a)
    return math.copysign(x, rate_dps)


def angle_to_stick(deg):
    """Stick value (us) that makes Betaflight ANGLE mode target `deg` degrees."""
    return RC_MID + rate_to_deflection(deg / ANGLE_LIMIT_DEG * RATE_MAX_DPS) * 500.0


@dataclass
class Gains:
    hover: float = 1640.0       # throttle (us) that roughly holds height; lift-off was 1660
    kp_z: float = 130.0         # us of throttle per metre of height error
    ki_z: float = 40.0          # us per (metre * second): removes steady height error
    kd_z: float = 100.0         # us per m/s of vertical speed error: damping
    kp_pos: float = 0.75        # (m/s) of velocity command per metre of position error
    max_vel: float = 1.0        # m/s, limit on the commanded horizontal speed
    kp_vel: float = 1.6         # (m/s^2) per m/s of velocity error
    ki_vel: float = 0.0         # (m/s^2) per (m/s * s): removes steady velocity error (wind, drag)
    kp_yaw: float = 2.0         # (deg/s) per degree of heading error
    max_yaw_rate: float = 60.0  # deg/s, limit on the commanded turn rate
    yaw_deadband_deg: float = 2.0   # heading error ignored (stick centred) below this
    max_acc: float = 2.0        # horizontal acceleration limit, m/s^2
    max_tilt: float = 12.0      # tilt limit, deg
    thr_min_air: float = 1150.0
    thr_max: float = 1850.0


def limit_norm(x, y, limit):
    """Scale (x, y) down to length `limit` if longer, keeping its direction."""
    n = math.hypot(x, y)
    return (x * limit / n, y * limit / n) if n > limit else (x, y)


class OuterLoop:
    def __init__(self, gains: Gains):
        self.g = gains
        self.iz = 0.0
        self.iv = [0.0, 0.0]            # velocity-loop integral (m/s^2)
        # Last commands, kept for logging: velocity (m/s), roll/pitch (deg).
        self.vel_cmd = (0.0, 0.0)
        self.att_cmd = (0.0, 0.0)

    def reset(self):
        self.iz = 0.0
        self.iv = [0.0, 0.0]

    def altitude(self, z_sp, vz_sp, st, dt):
        """Throttle (us) to reach height z_sp (m) with vertical speed vz_sp (m/s)."""
        g = self.g
        ez = z_sp - st['pos'][2]
        evz = vz_sp - st['vel'][2]
        self.iz = max(-150.0, min(150.0, self.iz + g.ki_z * ez * dt))
        thr = g.hover + g.kp_z * ez + g.kd_z * evz + self.iz
        # Tilted thrust has less vertical component: scale up by 1/cos(roll)cos(pitch).
        tilt = math.cos(math.radians(st['roll'])) * math.cos(math.radians(st['pitch']))
        thr = RC_LOW + (thr - RC_LOW) / max(0.7, tilt)
        return max(g.thr_min_air, min(g.thr_max, thr))

    def position(self, xy_sp, st, vel_sp=(0.0, 0.0), acc_sp=(0.0, 0.0), dt=0.02):
        """Roll and pitch angles (deg) that track a setpoint at xy_sp moving with
        velocity vel_sp and acceleration acc_sp. Position loop: the error in metres
        becomes a velocity command on top of the setpoint's own velocity (feed-forward),
        limited to max_vel in magnitude (Euclidean, so diagonal moves are not faster)."""
        g = self.g
        vx = vel_sp[0] + g.kp_pos * (xy_sp[0] - st['pos'][0])
        vy = vel_sp[1] + g.kp_pos * (xy_sp[1] - st['pos'][1])
        vx, vy = limit_norm(vx, vy, g.max_vel)
        return self.velocity((vx, vy), st, acc_sp, dt)

    def velocity(self, vel_cmd, st, acc_ff=(0.0, 0.0), dt=0.02):
        """Velocity loop + attitude: roll and pitch angles (deg) that make the drone fly
        at vel_cmd (world m/s). acc_ff is the acceleration the command is known to have."""
        g = self.g
        self.vel_cmd = tuple(vel_cmd)
        ev = [vel_cmd[i] - st['vel'][i] for i in range(2)]
        for i in range(2):
            self.iv[i] = max(-0.5, min(0.5, self.iv[i] + g.ki_vel * ev[i] * dt))
        ax = acc_ff[0] + g.kp_vel * ev[0] + self.iv[0]
        ay = acc_ff[1] + g.kp_vel * ev[1] + self.iv[1]
        ax, ay = limit_norm(ax, ay, g.max_acc)
        # Attitude: world acceleration -> body forward/left using the current heading,
        # then the tilt that produces it (a = g * tan(tilt)).
        yaw = math.radians(st['yaw'])
        fwd = ax * math.cos(yaw) + ay * math.sin(yaw)
        left = -ax * math.sin(yaw) + ay * math.cos(yaw)
        pitch_deg = math.degrees(math.atan2(fwd, G))     # nose down -> accelerate forward
        roll_deg = math.degrees(math.atan2(-left, G))    # roll right -> accelerate right (-left)
        lim = g.max_tilt
        self.att_cmd = (max(-lim, min(lim, roll_deg)), max(-lim, min(lim, pitch_deg)))
        return self.att_cmd

    def heading(self, yaw_sp, st, rate_ff=0.0):
        """Yaw stick (us) that turns towards heading yaw_sp (deg). rate_ff (deg/s, + = CCW)
        is how fast the setpoint itself is turning: without it a P loop can only follow a
        steadily turning heading by lagging behind it (lag = turn rate / kp_yaw, e.g.
        34 deg/s on the helix -> 17 deg)."""
        err = (yaw_sp - st['yaw'] + 180.0) % 360.0 - 180.0   # + : need to turn left (CCW)
        # Deadband: in Gazebo + Betaflight SITL, constant small corrections around a held
        # heading grew into a +-7 deg, 2.5 Hz yaw wobble (flight 20261130_154909; gone
        # with kp_yaw 0). Errors inside the band leave the stick centred; outside it the
        # band is subtracted, so the command still starts from zero (no jump).
        db = self.g.yaw_deadband_deg
        err = math.copysign(max(0.0, abs(err) - db), err)
        lim = self.g.max_yaw_rate
        rate_ccw = max(-lim, min(lim, rate_ff + self.g.kp_yaw * err))
        return RC_MID - rate_to_deflection(rate_ccw) * 500.0  # yaw stick right = clockwise
