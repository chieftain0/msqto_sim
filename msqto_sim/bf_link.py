"""Talking to Betaflight SITL and to the Gazebo bridge from Python.

Three channels, all on localhost:
  RcSender      UDP 9004 -> Betaflight   "radio sticks": 16 RC channels, 50 Hz
  Msp           TCP 5761 <-> Betaflight  MSP request/response (armed flag, attitude, motors)
  GroundTruth   UDP 9005 <- bridge       true position/velocity/attitude, 200 Hz

Only ONE program may hold the MSP connection: close Betaflight Configurator
(and websockify) before running a script that uses Msp.
"""
import math
import socket
import struct
import threading
import time

HOST = '127.0.0.1'
PORT_RC, PORT_TRUTH, PORT_MSP = 9004, 9005, 5761

# RC channel values are pulse widths in microseconds: 1000 = min, 1500 = centre, 2000 = max.
RC_LOW, RC_MID, RC_HIGH = 1000, 1500, 2000
# Channel order "AETR": roll (aileron), pitch (elevator), throttle, yaw (rudder), then AUX.
CHANNELS = {'roll': 0, 'pitch': 1, 'throttle': 2, 'yaw': 3, 'arm': 4, 'angle': 5}

MSP_STATUS, MSP_MOTOR, MSP_ATTITUDE, MSP_ALTITUDE, MSP_BOXIDS = 101, 104, 108, 109, 119


class RcSender(threading.Thread):
    """Sends '<d16H' (wall time, 16 channels) to Betaflight every `period` seconds.
    Betaflight treats a gap in these packets as radio loss (failsafe)."""

    def __init__(self, port=PORT_RC, period=0.02):
        super().__init__(daemon=True)
        self.addr, self.period = (HOST, port), period
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.ch = [RC_MID, RC_MID, RC_LOW, RC_MID] + [RC_LOW] * 12
        self.stop_evt = threading.Event()

    def set(self, **channels):
        """e.g. rc.set(throttle=1600, arm=RC_HIGH). Values are clamped to 1000..2000."""
        with self.lock:
            for name, value in channels.items():
                self.ch[CHANNELS[name]] = int(round(min(max(value, RC_LOW), RC_HIGH)))

    def get(self, name):
        with self.lock:
            return self.ch[CHANNELS[name]]

    def snapshot(self):
        with self.lock:
            return list(self.ch)

    def _send(self):
        self.sock.sendto(struct.pack('<d16H', time.time(), *self.snapshot()), self.addr)

    def run(self):
        nxt = time.monotonic()
        while not self.stop_evt.is_set():
            self._send()
            nxt += self.period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def kill(self):
        """Throttle low, sticks centred, disarm, and keep sending that for 0.5 s."""
        self.set(throttle=RC_LOW, roll=RC_MID, pitch=RC_MID, yaw=RC_MID, arm=RC_LOW)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self._send()
            time.sleep(self.period)
        self.stop_evt.set()


class Msp:
    """Minimal MSP v1 client. Frame: '$M<' size cmd payload checksum (XOR of size, cmd, payload)."""

    def __init__(self, port=PORT_MSP, timeout=1.0):
        self.timeout = timeout
        self.s = socket.create_connection((HOST, port), timeout=timeout)
        self.s.settimeout(timeout)
        self.buf = b''

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def request(self, cmd, payload=b''):
        ck = len(payload) ^ cmd
        for b in payload:
            ck ^= b
        self.s.sendall(b'$M<' + bytes([len(payload), cmd]) + payload + bytes([ck]))
        deadline = time.monotonic() + self.timeout
        while True:
            i = self.buf.find(b'$M')
            if i < 0:
                self.buf = self.buf[-1:]          # keep a possible leading '$'
            else:
                self.buf = self.buf[i:]
                if len(self.buf) >= 5:
                    direction, size, c = self.buf[2:3], self.buf[3], self.buf[4]
                    if len(self.buf) >= 6 + size:
                        data, rck = self.buf[5:5 + size], self.buf[5 + size]
                        self.buf = self.buf[6 + size:]
                        calc = size ^ c
                        for b in data:
                            calc ^= b
                        if calc != rck or c != cmd:
                            continue
                        if direction == b'!':
                            raise RuntimeError(f'Betaflight returned an MSP error for command {cmd}')
                        if direction == b'>':
                            return data
                        continue
            if time.monotonic() > deadline:
                raise TimeoutError(f'MSP command {cmd} timed out')
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('MSP connection closed by Betaflight')
            self.buf += chunk

    # -- decoded requests (field layouts from src/main/msp/msp.c of the pinned firmware)
    def arm_bit(self):
        """Bit of the STATUS mode flags that means ARMED (the position of box id 0)."""
        boxids = list(self.request(MSP_BOXIDS))
        if 0 not in boxids:
            raise RuntimeError('ARM box not found in MSP_BOXIDS')
        return boxids.index(0)

    def status(self):
        cycle_us, i2c_errors, sensors, mode_flags = struct.unpack_from('<HHHI', self.request(MSP_STATUS))
        return {'cycle_us': cycle_us, 'i2c_errors': i2c_errors, 'sensors': sensors, 'mode_flags': mode_flags}

    def motors(self):
        """First four motor outputs (Betaflight units, ~1000..2000), BF order RR, FR, RL, FL."""
        return list(struct.unpack_from('<4H', self.request(MSP_MOTOR)))

    def attitude(self):
        """Betaflight's own estimate: roll, pitch (deg), heading (deg)."""
        roll, pitch, yaw = struct.unpack_from('<hhh', self.request(MSP_ATTITUDE))
        return roll / 10.0, pitch / 10.0, float(yaw)

    def altitude_m(self):
        alt_cm, = struct.unpack_from('<i', self.request(MSP_ALTITUDE))
        return alt_cm / 100.0


class BetaflightMonitor(threading.Thread):
    """Polls the ARMED flag and Betaflight's attitude estimate every `period` seconds (50 ms;
    bf_attitude.BetaflightAttitude asks for 10 ms). Only one MSP connection is allowed, so
    everything shares one monitor: BetaflightMonitor.shared()."""

    _shared = None

    @classmethod
    def shared(cls, period=None):
        """The one monitor of this process (created and started on first use); a period given
        here makes it poll at least that often."""
        if cls._shared is None:
            cls._shared = cls()
            cls._shared.start()
        if period is not None:
            cls._shared.period = min(cls._shared.period, period)
        return cls._shared

    def __init__(self, port=PORT_MSP, period=0.05):
        super().__init__(daemon=True)
        self.msp = Msp(port)
        self.arm_bit = self.msp.arm_bit()
        self.armed, self.ok = False, True
        self.period = period
        self.roll = self.pitch = self.yaw = 0.0
        self.t_att = None               # time.monotonic() of the latest attitude reading
        self.reads = 0                  # attitude readings so far

    def run(self):
        while True:
            try:
                self.armed = bool((self.msp.status()['mode_flags'] >> self.arm_bit) & 1)
                self.roll, self.pitch, self.yaw = self.msp.attitude()
                self.t_att = time.monotonic()
                self.reads += 1
            except Exception:
                self.ok = False
                return
            time.sleep(self.period)


def quat_to_euler_deg(w, x, y, z):
    """Roll, pitch, yaw in degrees from an FLU-body -> ENU-world quaternion.
    + roll = right side down, + pitch = nose DOWN, + yaw = counter-clockwise from +x."""
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


class GroundTruth(threading.Thread):
    """Latest true state from the bridge: '<14d' = t, pos ENU, vel ENU, quat wxyz, body rates FLU."""

    PACKET = struct.Struct('<14d')

    def __init__(self, port=PORT_TRUTH):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((HOST, port))
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.state, self.rx_time = None, 0.0

    def run(self):
        while True:
            try:
                data = self.sock.recv(256)
            except socket.timeout:
                continue
            if len(data) != self.PACKET.size:
                continue
            v = self.PACKET.unpack(data)
            roll, pitch, yaw = quat_to_euler_deg(*v[7:11])
            state = {'t': v[0], 'pos': v[1:4], 'vel': v[4:7], 'rates': v[11:14],
                     'roll': roll, 'pitch': pitch, 'yaw': yaw}
            with self.lock:
                self.state, self.rx_time = state, time.monotonic()

    def get(self):
        """(state dict or None, age in seconds)."""
        with self.lock:
            return self.state, time.monotonic() - self.rx_time
