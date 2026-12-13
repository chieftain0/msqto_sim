#!/usr/bin/env python3
"""Ground tests: run these after changing the model, mixer, motor order or Betaflight config.

  /usr/bin/python3 tools/ground_test.py axes    # motor mapping check, drone stays on the floor
  /usr/bin/python3 tools/ground_test.py hover   # ONLY after axes passes: find lift-off throttle

axes   Arms in ACRO (rate) mode at low throttle (1150, below airmode start so the
       I-term stays reset), then gives one small stick pulse at a time (roll right,
       pitch forward, yaw right; +20 us for 1 s). On the floor the drone cannot rotate,
       so Betaflight keeps pushing the motors that WOULD rotate it. We check that the
       right motors speed up:
         roll right    -> left rotors 0 (FL), 3 (RL) faster
         pitch forward -> rear rotors 1 (RR), 3 (RL) faster
         yaw right     -> CCW rotors 0, 1 faster (their drag torque turns the body clockwise)
       Betaflight motor order RR, FR, RL, FL (motor 1..4) = model rotors 1, 2, 3, 0.
       Also checks the bridge's rotor targets in the newest logs/gz_*.log, if present.
hover  Arms in ANGLE mode and ramps throttle +5 us every 0.25 s until Betaflight's
       altitude estimate rises 10 cm. Aborts on > 25 deg tilt or > 0.6 m.

Always disarms on exit. Close Betaflight Configurator first (one MSP client only).
"""
import argparse
import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
from msqto_sim.bf_link import RC_HIGH, RC_LOW, RC_MID, Msp, RcSender  # noqa: E402

STICK = 20             # us: tiny, so the ground-locked controller does not saturate motors
PULSE_S = 1.0
MOTOR_LIMIT = 1450     # abort if any motor goes above this in the axes test
BF_TO_ROTOR = [1, 2, 3, 0]
ROTOR_NAMES = {0: 'FL', 1: 'RR', 2: 'FR', 3: 'RL'}
TESTS = [  # name, channel, rotors expected to speed up
    ('roll right', 'roll', {0, 3}),
    ('pitch forward', 'pitch', {1, 3}),
    ('yaw right', 'yaw', {0, 1}),
]
GZ_LINE = re.compile(r'^\((\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\).*\[MSQTO\].*targets=([-\d.e+ ]+?) joint_rad_s=')


class Tester:
    def __init__(self, writer):
        self.rc = RcSender()
        self.msp = Msp()
        self.arm_bit = self.msp.arm_bit()
        self.w = writer
        self.t0 = time.monotonic()

    def sample(self, phase):
        flags = self.msp.status()['mode_flags']
        s = {'armed': bool((flags >> self.arm_bit) & 1), 'motors': self.msp.motors(),
             'alt_m': self.msp.altitude_m()}
        s['roll'], s['pitch'], s['yaw'] = self.msp.attitude()
        rc = self.rc.snapshot()
        self.w.writerow([f'{time.monotonic() - self.t0:.3f}', f'{time.time():.3f}', phase, *rc[:6],
                         int(s['armed']), *s['motors'], s['roll'], s['pitch'], s['yaw'], s['alt_m']])
        return s

    def hold(self, seconds, phase, poll=0.1, motor_limit=None):
        samples, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            s = self.sample(phase)
            if motor_limit and max(s['motors']) > motor_limit:
                raise RuntimeError(f'motor {max(s["motors"])} > {motor_limit} during "{phase}"')
            if not s['armed'] and phase not in ('pre-arm', 'disarmed', 'cut'):
                raise RuntimeError(f'Betaflight disarmed unexpectedly during "{phase}"')
            samples.append(s)
            time.sleep(poll)
        return samples

    def arm(self, throttle, angle_mode):
        self.rc.set(throttle=RC_LOW, angle=RC_HIGH if angle_mode else RC_LOW)
        for attempt in range(2):
            self.rc.set(arm=RC_LOW)
            self.hold(3.0 if attempt == 0 else 2.0, 'pre-arm')
            self.rc.set(arm=RC_HIGH)
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                if self.sample('pre-arm')['armed']:
                    self.rc.set(throttle=throttle)
                    print(f'[info] armed; throttle {throttle}, {"ANGLE" if angle_mode else "ACRO"} mode')
                    return
                time.sleep(0.1)
        raise RuntimeError('Betaflight did not arm (type `status` in the CLI to see why)')

    def disarm(self):
        self.rc.set(throttle=RC_LOW, roll=RC_MID, pitch=RC_MID, yaw=RC_MID, arm=RC_LOW)
        self.hold(1.5, 'disarmed')


def mean_motors(samples):
    return [sum(s['motors'][i] for s in samples) / len(samples) for i in range(4)]


def gap(per_rotor, expected_up):
    """How much slower the fastest 'should not speed up' rotor is than the slowest expected one."""
    return min(per_rotor[r] for r in expected_up) - max(per_rotor[r] for r in range(4) if r not in expected_up)


def gz_targets(path, t_start, t_end):
    """Bridge rotor targets (rad/s, rotors 0..3) from the 1 Hz [MSQTO] lines of a Gazebo log."""
    rows = []
    if path:
        for line in open(path, errors='replace'):
            m = GZ_LINE.match(line)
            if m and t_start <= datetime.strptime(m.group(1), '%Y-%m-%d %H:%M:%S.%f').timestamp() <= t_end:
                vals = [float(v) for v in m.group(2).split()]
                if len(vals) == 4:
                    rows.append(vals)
    return rows


def test_axes(t, args):
    all_ok = True
    for name, channel, expected_up in TESTS:
        # Re-arm per axis: on the floor the correction keeps building, re-arming resets it.
        t.arm(args.throttle, angle_mode=False)
        base = mean_motors(t.hold(1.5, 'baseline', poll=0.05)[10:])
        t.rc.set(**{channel: RC_MID + STICK})
        w0 = time.time()
        pulse = mean_motors(t.hold(PULSE_S, name, poll=0.05, motor_limit=MOTOR_LIMIT)[2:])
        w1 = time.time()
        t.disarm()
        delta = [0.0] * 4
        for i in range(4):
            delta[BF_TO_ROTOR[i]] = pulse[i] - base[i]
        ok = gap(delta, expected_up) >= args.min_gap
        print(f'\n{name.upper():14s} expect faster: ' + ', '.join(f'{r}({ROTOR_NAMES[r]})' for r in sorted(expected_up)))
        print('  motor change by rotor: ' + '  '.join(f'r{r}({ROTOR_NAMES[r]}) {delta[r]:+6.1f}' for r in range(4)))
        print(f'  Betaflight mixer -> rotor mapping: {"PASS" if ok else "FAIL"} (gap {gap(delta, expected_up):+.1f})')
        gz = gz_targets(args.gz_log, w0 + 0.1, w1 + 0.3)
        if gz:
            mean = [sum(r[k] for r in gz) / len(gz) for k in range(4)]
            gz_ok = gap(mean, expected_up) > 0
            print(f'  Gazebo rotor targets (rad/s): {[round(v) for v in mean]} -> {"PASS" if gz_ok else "FAIL"}')
            ok = ok and gz_ok
        else:
            print('  Gazebo rotor targets: no [MSQTO] log line inside the pulse (rerun to catch one)')
        all_ok = all_ok and ok
    print('\nOVERALL:', 'PASS - mixer, motor order and spin directions agree' if all_ok else 'FAIL - do not fly')


def test_hover(t, args):
    t.arm(RC_LOW, angle_mode=True)
    t.hold(1.0, 'armed-idle')
    ground = t.hold(1.0, 'ground-ref')
    alt0 = sum(s['alt_m'] for s in ground) / len(ground)
    throttle, liftoff = RC_LOW, None
    while throttle < args.max_throttle and not liftoff:
        throttle += 5
        t.rc.set(throttle=throttle)
        for s in t.hold(0.25, 'ramp', poll=0.05):
            if abs(s['roll']) > 25 or abs(s['pitch']) > 25:
                raise RuntimeError(f'attitude roll={s["roll"]} pitch={s["pitch"]} at throttle {throttle}')
            if s['alt_m'] - alt0 > 0.6:
                raise RuntimeError(f'climbed above 0.6 m at throttle {throttle}')
            if liftoff is None and s['alt_m'] - alt0 > 0.10:
                liftoff = (throttle, s)
    t.rc.set(throttle=RC_LOW)
    t.hold(1.5, 'cut')
    if liftoff:
        thr, s = liftoff
        print(f'\nLift-off at throttle {thr} (alt +{s["alt_m"] - alt0:.2f} m), motors {s["motors"]}')
        print(f'Use a hover throttle a little below that: fly.py ... --hover {thr - 20}')
    else:
        print(f'\nNo lift-off up to throttle {throttle}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('plan', choices=['axes', 'hover'])
    ap.add_argument('--throttle', type=int, default=1150, help='axes: throttle while armed (keep low)')
    ap.add_argument('--max-throttle', type=int, default=1850, help='hover: ramp limit')
    ap.add_argument('--min-gap', type=float, default=2.0, help='axes: min motor difference to pass')
    ap.add_argument('--gz-log', help='Gazebo log to check rotor targets in (default: newest logs/gz_*.log)')
    args = ap.parse_args()
    if args.plan == 'axes' and args.throttle > 1250:
        ap.error('axes is a ground test: keep --throttle at or below 1250')
    if args.gz_log is None:
        logs = sorted((SIM / 'logs').glob('gz_*.log'), key=lambda p: p.stat().st_mtime)
        args.gz_log = str(logs[-1]) if logs else None

    (SIM / 'logs').mkdir(exist_ok=True)
    path = SIM / 'logs' / f'ground_{args.plan}_{time.strftime("%Y%m%d_%H%M%S")}.csv'
    t = None
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'wall', 'phase', 'rc_roll', 'rc_pitch', 'rc_thr', 'rc_yaw', 'rc_arm', 'rc_angle',
                    'armed', 'm1_RR', 'm2_FR', 'm3_RL', 'm4_FL', 'roll_deg', 'pitch_deg', 'yaw_deg', 'alt_m'])
        try:
            t = Tester(w)
            t.rc.start()
            print(f'[info] Gazebo log: {args.gz_log or "none found"}')
            (test_axes if args.plan == 'axes' else test_hover)(t, args)
        except KeyboardInterrupt:
            print('\n[info] Ctrl+C')
        except Exception as e:  # noqa: BLE001 - always disarm
            print(f'\n[error] {e}')
        finally:
            if t:
                t.rc.kill()
                t.msp.close()
    print(f'[info] disarmed. CSV: {path}')


if __name__ == '__main__':
    main()
