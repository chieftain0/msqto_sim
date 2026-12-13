"""Attitude from Betaflight's own estimate, read over MSP:
fly.py ... --attitude betaflight   (replaces imu_filter_madgwick and the odom EKF's yaw).

Betaflight already fuses its gyro and accelerometer into an attitude to fly the drone.
MSP_ATTITUDE gives roll and pitch in 0.1 deg steps and the heading in whole degrees
(bf_link.Msp.attitude), polled here every 10 ms through the one shared MSP connection
(bf_link.BetaflightMonitor.shared()).

Used as the `imu` of ToFEstimator (which only takes t, roll, pitch, yaw from it): get()
returns Gazebo's state (time; the true position is kept for logging only) with roll /
pitch / yaw replaced by Betaflight's. Conventions:
  * roll and pitch: as Betaflight reports them, which matches our attitude convention
    (checked against Gazebo in flights 20261208_121826 / 135653: 0.2 deg RMS)
  * yaw: Betaflight's heading is a compass heading (clockwise, 0..359); ours is
    counter-clockwise, 0 = the heading at start (as guide 4's frame): yaw = -(heading - heading at start)
    (checked in flight 20261204_224525: heading 270 -> 271 as the true yaw went 0 -> -1)
Whole-degree heading steps cost guide 4 nothing measurable (replay of 121826: 1.4 / 1.2 cm
against 1.4 / 1.1 cm); its wall correction (--wall-heading) removes the gyro's drift.

In SITL, Betaflight's attitude comes from the bridge's noise-free gyro / accelerometer /
attitude (bridge/MsqtoBetaflightBridge.cc), so it is better here than on a real drone: use
--gyro-bias-dps to test heading drift.
"""
import math
import time

from .bf_link import BetaflightMonitor, GroundTruth


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class BetaflightAttitude:
    LOG_COLUMNS = ['att_roll', 'att_pitch', 'att_yaw', 'true_roll', 'true_pitch', 'true_yaw', 'att_age']

    def __init__(self, period=0.01, wait_s=5.0, monitor=None, truth=None):
        self.period, self.wait_s = period, wait_s
        self.mon = monitor              # bf_link.BetaflightMonitor (shared), set in start()
        self.truth = truth or GroundTruth()
        self.heading0 = None            # Betaflight heading at start (deg)
        self.last = None                # (estimate, truth) for the log

    def start(self):
        self.truth.start()
        if self.mon is None:
            self.mon = BetaflightMonitor.shared(self.period)
        end = time.monotonic() + self.wait_s
        while self.mon.t_att is None and time.monotonic() < end:
            time.sleep(0.01)
        if self.mon.t_att is None:
            raise RuntimeError(f'no attitude from Betaflight (MSP) after {self.wait_s:.0f} s: is Betaflight '
                               'SITL running and Configurator closed?')
        self.heading0 = self.mon.yaw
        print(f'[info] attitude from Betaflight over MSP (every {self.mon.period * 1000:.0f} ms), '
              f'heading at start {self.heading0:.0f} deg = yaw 0')

    def get(self):
        st, age = self.truth.get()
        if st is None or self.mon is None or self.mon.t_att is None:
            return None, age
        if self.heading0 is None:
            self.heading0 = self.mon.yaw
        out = dict(st)
        out['roll'], out['pitch'] = self.mon.roll, self.mon.pitch
        out['yaw'] = wrap_deg(-(self.mon.yaw - self.heading0))
        out['att_age'] = max(0.0, time.monotonic() - self.mon.t_att)
        self.last = (out, st)
        return out, age

    def true_state(self):
        return self.truth.get()[0]

    def log_values(self):
        if self.last is None:
            return ['nan'] * len(self.LOG_COLUMNS)
        est, tru = self.last
        return [f'{est[k]:.3f}' for k in ('roll', 'pitch', 'yaw')] + \
               [f'{tru[k]:.3f}' for k in ('roll', 'pitch', 'yaw')] + [f'{est.get("att_age", math.nan):.3f}']
