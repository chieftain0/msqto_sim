"""State sources that stand in for a real position estimate (fly.py --noisy, for controller tests).

Flight reads its state through `.start()` and `.get() -> (state, age)`. GroundTruth
(bf_link) is perfect; NoisyTruth wraps it and makes it as bad as a real estimator:

  * white noise   every sample jitters (sensor noise)
  * drift         a slowly wandering offset (random walk), like a ToF-only estimate between
                  walls (no wall in range = nothing to correct it)
  * delay         the drone only sees where it was `delay_s` ago (filter + link latency)

The untouched truth stays available as `.true_state()`, so logs and waypoint errors
report where the drone really was, not where it believed it was.
"""
import math
import random
import threading
from collections import deque
from dataclasses import dataclass

from .bf_link import GroundTruth


@dataclass
class NoiseConfig:
    noise_xy: float = 0.01      # m, white noise (1 sigma) on x and y
    noise_z: float = 0.005      # m, white noise on height (down ToF is good)
    drift_xy: float = 0.02      # m/sqrt(s), random-walk drift of the x/y offset
    drift_z: float = 0.0        # m/sqrt(s), random-walk drift of the height offset
    noise_vel: float = 0.03     # m/s, white noise on velocity (from differenced ToF ranges)
    delay_s: float = 0.05       # s, latency of the whole estimate
    seed: int = 1               # same seed -> same noise, so runs are comparable


class NoisyTruth:
    def __init__(self, cfg=None, truth=None):
        self.cfg = cfg or NoiseConfig()
        self.truth = truth or GroundTruth()
        self.rng = random.Random(self.cfg.seed)
        self.offset = [0.0, 0.0, 0.0]   # current drift (m), world frame
        self.history = deque()          # (sim time, noisy state) newest last
        self.last_t = None
        self.lock = threading.Lock()

    def start(self):
        self.truth.start()

    def true_state(self):
        return self.truth.get()[0]

    def get(self):
        """(noisy, delayed state or None, age in seconds), like GroundTruth.get()."""
        st, age = self.truth.get()
        if st is None:
            return None, age
        with self.lock:
            if st['t'] != self.last_t:
                self._add(st)
            # Oldest sample is the newest one that is at least delay_s old.
            newest = self.history[-1][0]
            while len(self.history) > 1 and self.history[1][0] <= newest - self.cfg.delay_s:
                self.history.popleft()
            t, noisy = self.history[0]
            return noisy, age + (newest - t)

    def _add(self, st):
        c, g = self.cfg, self.rng.gauss
        dt = 0.0 if self.last_t is None else max(0.0, st['t'] - self.last_t)
        self.last_t = st['t']
        if dt > max(0.5, 2 * self.cfg.delay_s):
            # Nobody asked for the state for a while (e.g. waiting to arm): what is buffered
            # is far older than the delay, so start the buffer again from this sample.
            self.history.clear()
        for i, drift in enumerate((c.drift_xy, c.drift_xy, c.drift_z)):
            self.offset[i] += g(0.0, drift * math.sqrt(dt))
        noise = (c.noise_xy, c.noise_xy, c.noise_z)
        noisy = dict(st)
        noisy['pos'] = tuple(p + o + g(0.0, n) for p, o, n in zip(st['pos'], self.offset, noise))
        noisy['vel'] = tuple(v + g(0.0, c.noise_vel) for v in st['vel'])
        self.history.append((st['t'], noisy))
