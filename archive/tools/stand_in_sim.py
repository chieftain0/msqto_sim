#!/usr/bin/env python3
"""
Stand-in physics for testing Betaflight + fly.py WITHOUT Gazebo (any Linux PC):

  bash scripts/start_betaflight.sh          # terminal 1
  python3 tools/stand_in_sim.py             # terminal 2, instead of start_gazebo.sh
  /usr/bin/python3 fly.py hover             # terminal 3

Mimics models/msqto + the bridge plugin:

  * 6-DoF rigid body, mass 0.200 kg, inertia from model.sdf (diagonal)
  * 4 rotors at (+-0.03, +-0.03, 0.018) m body FLU; 0 FL CCW, 1 RR CCW, 2 FR CW, 3 RL CW
  * Gazebo MulticopterMotorModel: first-order speed (tau up 0.02 s / down 0.03 s),
    thrust = 3.35175e-8 * w^2, drag torque = -dir * 0.006 * thrust
  * Flat ground at the settled base height 0.0289991 m
  * Betaflight I/O exactly like the bridge: FDM 144 B -> UDP 9003 at 1 kHz with
    wall-clock timestamps; motors 4 floats <- UDP 9002 (BF RR,FR,RL,FL -> rotors 1,2,3,0)
  * Ground truth -> UDP 9005 at 200 Hz (same packet as bridge v3)

This is NOT a replacement for Gazebo: no aerodynamic drag, simple ground contact,
no obstacles, no ToF. Optional argument: run time in seconds.
"""
import math
import os
import socket
import struct
import sys
import time

MASS, G = 0.200, 9.81
IXX, IYY, IZZ = 6.18658e-5, 8.70658e-5, 9.83277e-5
K_T, K_M, W_MAX = 3.35175e-8, 0.006, 6000.0
TAU_UP, TAU_DOWN = 0.02, 0.03
ROTORS = [(+0.03, +0.03, +1), (-0.03, -0.03, +1), (+0.03, -0.03, -1), (-0.03, +0.03, -1)]  # x, y, ccw=+1
BF_FOR_ROTOR = [3, 0, 1, 2]
Z_GROUND = 0.0289991
LAT0, LON0, EARTH = 40.4635, -79.51825, 6378137.0
DT = float(os.environ.get('STAND_IN_DT', 0.001))   # 0.002 on slow machines
# Yaw-rate sign sent to Betaflight in the FDM gyro field (bridge v3: +1 = +FLU z; v2 was -1)
YAW_GYRO_SIGN = float(os.environ.get('STAND_IN_YAW_GYRO_SIGN', '1'))


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def rot(q, v):            # body -> world
    w, x, y, z = q
    vx, vy, vz = v
    # v' = q v q*
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx))


def rot_inv(q, v):        # world -> body
    w, x, y, z = q
    return rot((w, -x, -y, -z), v)


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 1e9
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('127.0.0.1', 9002))
    rx.setblocking(False)

    p = [0.0, 0.0, Z_GROUND]
    v = [0.0, 0.0, 0.0]
    q = (1.0, 0.0, 0.0, 0.0)
    w_body = [0.0, 0.0, 0.0]
    rotor_w = [0.0] * 4
    cmd = [0.0] * 4
    last_cmd_wall = 0.0
    t_sim, step = 0.0, 0
    t0 = time.monotonic()
    nxt = t0
    while time.monotonic() - t0 < duration:
        try:
            while True:
                data = rx.recv(64)
                if len(data) == 16:
                    vals = struct.unpack('<4f', data)
                    if all(0.0 <= x <= 1.0 for x in vals):
                        cmd = list(vals)
                        last_cmd_wall = time.monotonic()
        except BlockingIOError:
            pass
        fresh = time.monotonic() - last_cmd_wall < 0.25

        # motors
        thrust_total, torque = 0.0, [0.0, 0.0, 0.0]
        for r, (rx_, ry_, d) in enumerate(ROTORS):
            target = W_MAX * cmd[BF_FOR_ROTOR[r]] if fresh else 0.0
            tau = TAU_UP if target > rotor_w[r] else TAU_DOWN
            rotor_w[r] += (target - rotor_w[r]) * min(1.0, DT / tau)
            f = K_T * rotor_w[r] ** 2
            thrust_total += f
            torque[0] += ry_ * f          # r x (0,0,f)
            torque[1] += -rx_ * f
            torque[2] += -d * K_M * f

        # translational
        f_world = rot(q, (0.0, 0.0, thrust_total))
        a = [f_world[0] / MASS, f_world[1] / MASS, f_world[2] / MASS - G]
        on_ground = p[2] <= Z_GROUND + 1e-6 and a[2] <= 0 and v[2] <= 0
        if on_ground:
            a = [0.0, 0.0, 0.0]
            v = [0.0, 0.0, 0.0]
            p[2] = Z_GROUND
            # resting on ground: level, no roll/pitch rate; keep yaw
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
            q = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
            w_body = [0.0, 0.0, 0.0]
        else:
            for i in range(3):
                v[i] += a[i] * DT
                p[i] += v[i] * DT
            if p[2] < Z_GROUND:
                p[2] = Z_GROUND
            # rotational (Euler's equations)
            wx, wy, wz = w_body
            dwx = (torque[0] - (IZZ - IYY) * wy * wz) / IXX
            dwy = (torque[1] - (IXX - IZZ) * wz * wx) / IYY
            dwz = (torque[2] - (IYY - IXX) * wx * wy) / IZZ
            w_body = [wx + dwx * DT, wy + dwy * DT, wz + dwz * DT]
            dq = qmul(q, (0.0, w_body[0] * DT / 2, w_body[1] * DT / 2, w_body[2] * DT / 2))
            q = tuple(q[i] + dq[i] for i in range(4))
            n = math.sqrt(sum(c * c for c in q))
            q = tuple(c / n for c in q)
        t_sim += DT
        step += 1

        # sensors exactly as the bridge builds them
        sf = rot_inv(q, (a[0], a[1], a[2] + G))   # specific force, body FLU
        qf = (q[0], q[1], -q[2], -q[3])           # Rx(pi) * q * Rx(pi)^-1
        lon = LON0 - p[0] / (EARTH * math.cos(math.radians(LAT0))) / (math.pi / 180)
        lat = LAT0 - p[1] / EARTH / (math.pi / 180)
        pressure = 101325.0 * max(0.01, 1.0 - 2.25577e-5 * p[2]) ** 5.25588
        wall = time.monotonic() - t0
        fdm = struct.pack('<18d', wall, w_body[0], -w_body[1], YAW_GYRO_SIGN * w_body[2],
                          sf[0], -sf[1], -sf[2], *qf, *v, lon, lat, p[2], pressure)
        tx.sendto(fdm, ('127.0.0.1', 9003))
        if step % max(1, round(0.005 / DT)) == 0:
            truth = struct.pack('<14d', t_sim, *p, *v, *q, *w_body)
            tx.sendto(truth, ('127.0.0.1', 9005))

        nxt += DT
        sl = nxt - time.monotonic()
        if sl > 0:
            time.sleep(sl)
        elif sl < -0.05:
            print(f'[stand-in] stalled {-sl*1000:.0f} ms at t_sim={t_sim:.2f}', flush=True)
            nxt = time.monotonic()


if __name__ == '__main__':
    main()
