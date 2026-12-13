#!/usr/bin/env python3
"""
MSQTO Betaflight SITL diagnostic tool.

What it does (one program, so runs are reproducible):
  * Sends RC packets continuously to Betaflight on UDP 9004 (50 Hz, AETR + AUX).
  * Reads Betaflight state over MSP on TCP 5761, one request at a time:
      - MSP_BOXIDS (119): finds which flight-mode bit means ARM (permanent box id 0)
      - MSP_STATUS (101): cycle time, sensor flags, flight-mode flags (uint32 at offset 6)
      - MSP_MOTOR  (104): motor outputs (uint16 each)
  * Logs every sample to a timestamped CSV.
  * Always sends DISARM + low throttle on exit (Ctrl+C, error, or normal end).

Plans:
  idle : disarmed, throttle 1000, runs until Ctrl+C or --duration seconds
  arm  : disarm 5 s -> arm 3 s -> disarm 2 s, throttle stays 1000 the whole time

IMPORTANT: Close Betaflight Configurator (and websockify) before running this.
Only one client should talk to TCP 5761 at a time.

Verify the MSP field layouts against the pinned source before trusting results:
  grep -n "case MSP_STATUS:" -A25 src/main/msp/msp.c
"""
import argparse
import csv
import os
import socket
import struct
import threading
import time

MSP_STATUS = 101
MSP_MOTOR = 104
MSP_BOXIDS = 119

RC_LOW, RC_MID, RC_HIGH = 1000, 1500, 2000
IDX_ROLL, IDX_PITCH, IDX_THROTTLE, IDX_YAW, IDX_ARM, IDX_ANGLE = 0, 1, 2, 3, 4, 5


class RcSender(threading.Thread):
    """Sends struct('<d16H', wallclock, 16 channels) to Betaflight every `period` s."""

    def __init__(self, host, port, period=0.02):
        super().__init__(daemon=True)
        self.addr = (host, port)
        self.period = period
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.ch = [RC_MID, RC_MID, RC_LOW, RC_MID] + [RC_LOW] * 12
        self.stop_evt = threading.Event()
        self.sent = 0

    def set(self, idx, val):
        with self.lock:
            self.ch[idx] = int(val)

    def snapshot(self):
        with self.lock:
            return list(self.ch)

    def _send_once(self):
        self.sock.sendto(struct.pack('<d16H', time.time(), *self.snapshot()), self.addr)
        self.sent += 1

    def run(self):
        nxt = time.monotonic()
        while not self.stop_evt.is_set():
            self._send_once()
            nxt += self.period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def safe_disarm_burst(self, seconds=0.5):
        self.set(IDX_ARM, RC_LOW)
        self.set(IDX_THROTTLE, RC_LOW)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._send_once()
            time.sleep(self.period)


class Msp:
    """Minimal MSP v1 client with checksum validation and timeouts."""

    def __init__(self, host, port, timeout=1.0):
        self.timeout = timeout
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.s.settimeout(timeout)
        self.buf = b''

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def request(self, cmd, payload=b''):
        n = len(payload)
        ck = n ^ cmd
        for b in payload:
            ck ^= b
        self.s.sendall(b'$M<' + bytes([n, cmd]) + payload + bytes([ck]))

        deadline = time.monotonic() + self.timeout
        while True:
            i = self.buf.find(b'$M')
            if i < 0:
                self.buf = self.buf[-1:]  # keep a possible '$'
            else:
                self.buf = self.buf[i:]
                if len(self.buf) >= 5:
                    direction = self.buf[2:3]
                    size = self.buf[3]
                    c = self.buf[4]
                    if len(self.buf) >= 6 + size:
                        data = self.buf[5:5 + size]
                        rck = self.buf[5 + size]
                        self.buf = self.buf[6 + size:]
                        calc = size ^ c
                        for b in data:
                            calc ^= b
                        if calc != rck:
                            print(f'[warn] bad MSP checksum for cmd {c}, skipping')
                            continue
                        if direction == b'!' and c == cmd:
                            raise RuntimeError(f'Betaflight returned MSP error for cmd {cmd}')
                        if direction == b'>' and c == cmd:
                            return data
                        continue
            if time.monotonic() > deadline:
                raise TimeoutError(f'MSP cmd {cmd} timed out')
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('MSP connection closed by Betaflight')
            self.buf += chunk


def plan_arm_state(plan, t):
    """Return (want_arm, finished) for elapsed time t."""
    if plan == 'idle':
        return False, False
    # arm plan: disarm 5 s, arm 3 s, disarm 2 s
    if t < 5.0:
        return False, False
    if t < 8.0:
        return True, False
    if t < 10.0:
        return False, False
    return False, True


def main():
    ap = argparse.ArgumentParser(description='MSQTO Betaflight SITL RC + MSP diagnostic')
    ap.add_argument('--plan', choices=['idle', 'arm'], default='idle')
    ap.add_argument('--duration', type=float, default=0.0,
                    help='idle plan only: stop after N seconds (0 = until Ctrl+C)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--rc-port', type=int, default=9004)
    ap.add_argument('--msp-port', type=int, default=5761)
    ap.add_argument('--poll', type=float, default=0.2, help='MSP poll period (s)')
    ap.add_argument('--log-dir', default=os.path.expanduser('~/msqto_sitl/logs'))
    args = ap.parse_args()

    os.makedirs(args.log_dir, exist_ok=True)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    log_path = os.path.join(args.log_dir, f'diag_{args.plan}_{stamp}.csv')

    rc = RcSender(args.host, args.rc_port)
    rc.start()
    msp = None
    try:
        msp = Msp(args.host, args.msp_port)
        boxids = list(msp.request(MSP_BOXIDS))
        arm_bit = boxids.index(0) if 0 in boxids else None
        print(f'[info] box ids: {boxids}')
        print(f'[info] ARM flag bit: {arm_bit}')
        print(f'[info] logging to {log_path}')

        with open(log_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'rc_arm_cmd', 'rc_throttle', 'cycle_time_us', 'i2c_err',
                        'sensors_hex', 'mode_flags_hex', 'armed', 'm1', 'm2', 'm3', 'm4',
                        'rc_packets_sent'])
            t0 = time.monotonic()
            while True:
                t = time.monotonic() - t0
                want_arm, finished = plan_arm_state(args.plan, t)
                if finished or (args.plan == 'idle' and args.duration and t >= args.duration):
                    break
                rc.set(IDX_ARM, RC_HIGH if want_arm else RC_LOW)
                rc.set(IDX_THROTTLE, RC_LOW)

                st = msp.request(MSP_STATUS)
                cycle, i2c, sensors, flags = struct.unpack_from('<HHHI', st, 0)
                armed = bool((flags >> arm_bit) & 1) if arm_bit is not None else None
                mot = msp.request(MSP_MOTOR)
                motors = list(struct.unpack_from(f'<{len(mot) // 2}H', mot))[:4]
                motors += [None] * (4 - len(motors))

                ch = rc.snapshot()
                row = [f'{t:.2f}', ch[IDX_ARM], ch[IDX_THROTTLE], cycle, i2c,
                       f'0x{sensors:04x}', f'0x{flags:08x}', armed, *motors, rc.sent]
                w.writerow(row)
                f.flush()
                print(f't={t:6.2f}s arm_cmd={ch[IDX_ARM]} cycle={cycle}us '
                      f'armed={armed} motors={motors} rc_sent={rc.sent}')
                time.sleep(args.poll)
    except KeyboardInterrupt:
        print('\n[info] Ctrl+C received')
    finally:
        print('[info] sending DISARM + low throttle')
        rc.safe_disarm_burst()
        rc.stop_evt.set()
        if msp:
            msp.close()
        print(f'[info] done. CSV: {log_path}')


if __name__ == '__main__':
    main()
