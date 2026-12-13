"""Reading the six simulated ToF sensors from Gazebo.

Each sensor is a gpu_lidar with N x N rays (models/build_model.py), published as
gz.msgs.LaserScan on /msqto/tof/<name>. A VL53L5CX reports one distance per
zone; we keep the zone grid and also the closest zone, which is what a
single-point ToF would roughly report.

Range conventions from Gazebo: +inf = nothing within max range,
-inf = something closer than min range (4 cm). Both are kept as-is.

Needs the Gazebo Python bindings (python3-gz-transport, python3-gz-msgs), so run
with /usr/bin/python3 on the Gazebo machine, and the same GZ_PARTITION as Gazebo.
"""
import math
import os
import threading
import time

# Sensor name -> pointing direction in the body frame (FLU: x forward, y left, z up).
DIRECTIONS = {
    'front': (1, 0, 0), 'back': (-1, 0, 0),
    'left': (0, 1, 0), 'right': (0, -1, 0),
    'up': (0, 0, 1), 'down': (0, 0, -1),
}


class ToFArray:
    def __init__(self, topic_prefix='/msqto/tof'):
        # Must match scripts/start_gazebo.sh, which always uses "msqto". A different value
        # left in the shell (e.g. from a test) would make every sensor look silent.
        if os.environ.get('GZ_PARTITION', 'msqto') != 'msqto':
            print(f"[info] GZ_PARTITION was {os.environ['GZ_PARTITION']!r}; using 'msqto' like start_gazebo.sh")
        os.environ['GZ_PARTITION'] = 'msqto'
        from gz.transport import Node                    # imported here so the rest works without Gazebo
        from gz.msgs.laserscan_pb2 import LaserScan
        self.node = Node()                               # keep a reference or the subscriptions stop
        self.lock = threading.Lock()
        self.zones = {}     # name -> list of N*N ranges (m)
        self.stamp = {}     # name -> time.monotonic() of the last message
        self.count = {}     # name -> number of messages received (tells a new frame from an old one)
        for name in DIRECTIONS:
            topic = f'{topic_prefix}/{name}'
            if not self.node.subscribe(LaserScan, topic, self._callback(name)):
                raise RuntimeError(f'Could not subscribe to {topic}')

    def _callback(self, name):
        def on_scan(msg):
            with self.lock:
                self.zones[name] = list(msg.ranges)
                self.stamp[name] = time.monotonic()
                self.count[name] = self.count.get(name, 0) + 1
        return on_scan

    def ranges(self, max_age=0.5):
        """{name: closest zone distance in m}, only sensors heard from within max_age s.
        -inf (too close) is reported as 0.0 so comparisons like `< 0.3` stay safe."""
        now = time.monotonic()
        out = {}
        with self.lock:
            for name, zones in self.zones.items():
                if now - self.stamp[name] <= max_age and zones:
                    closest = min(zones)
                    out[name] = 0.0 if closest == -math.inf else closest
        return out

    def frames(self, max_age=0.5):
        """{name: (frame number, [N*N zone ranges])} for sensors heard from within max_age s.
        The frame number changes with every new message (tof_estimate uses it)."""
        now = time.monotonic()
        with self.lock:
            return {n: (self.count[n], list(z)) for n, z in self.zones.items()
                    if now - self.stamp[n] <= max_age and z}

    def zone_grid(self, name):
        """Latest N x N zone distances of one sensor as a list of rows, or None."""
        with self.lock:
            zones = self.zones.get(name)
        if not zones:
            return None
        n = int(round(math.sqrt(len(zones))))
        return [zones[r * n:(r + 1) * n] for r in range(n)]

    def wait(self, timeout=5.0):
        """True once every sensor has published at least once."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if len(self.ranges()) == len(DIRECTIONS):
                return True
            time.sleep(0.05)
        return False


def closest_ahead(ranges, direction_body, min_dot=0.3):
    """Smallest ToF reading among horizontal sensors facing within ~70 deg of a
    body-frame direction (x, y). None if no such sensor reported."""
    dx, dy = direction_body
    norm = math.hypot(dx, dy)
    if norm < 1e-9:
        return None
    hits = [r for name, r in ranges.items()
            if name not in ('up', 'down')
            and (DIRECTIONS[name][0] * dx + DIRECTIONS[name][1] * dy) / norm > min_dot]
    return min(hits) if hits else None
