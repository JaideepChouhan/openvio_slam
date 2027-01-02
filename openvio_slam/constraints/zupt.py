"""Bounded low-flow velocity corrections and independent stop confirmation."""
from collections import deque
from math import hypot, isfinite

import numpy as np

from .rest_bias import RestBias


class ZUPTDetector:
    """Keep the physical IMU history separate from camera evidence.

    Only STATIONARY means a confirmed stop. A short UNCERTAIN interval
    may retain the existing velocity prior to limit inertial drift.
    """

    def __init__(self, config: dict):
        self.gyro_var_threshold = config.get('zupt_gyro_var_threshold', .001)
        self.zupt_noise = config.get('zupt_noise', .001)
        self.gravity = config.get('gravity', 9.81)
        self.quiet_rate = config.get('zupt_quiet_rate', .05)
        self.steady_band = config.get('zupt_steady_band', .005)
        self.max_rate = config.get('zupt_max_rate', .5)
        self.quiet_force = config.get('zupt_quiet_force', .10)
        self.dwell = config.get('zupt_dwell_s', .20)
        self.release = config.get('zupt_release_s', .08)
        self.flow_limit = config.get('zupt_visual_flow_px_threshold', 1.)
        values = (self.gyro_var_threshold, self.zupt_noise, self.gravity,
                  self.quiet_rate, self.max_rate, self.steady_band, self.quiet_force,
                  self.dwell, self.release, self.flow_limit)
        if (any(type(x) not in (float, int) or not isfinite(x) or x <= 0 for x in values)
                or self.max_rate <= self.quiet_rate):
            raise ValueError("Invalid zero-velocity thresholds")
        window = config.get('rest_bias_s')
        confirm = config.get('confirm_stops', False)
        if type(confirm) is not bool or (confirm and window is None):
            raise ValueError('confirm_stops requires a rest_bias_s window')
        self.rest_bias = RestBias(window, confirm_stops=confirm) if window is not None else None
        self.window_size = 20
        self._history = deque()
        self._sum_rate = self._sum_square = self._sum_force = 0.
        self._rate = self._force = 0.
        self.reset_evidence()

    def reset_evidence(self):
        self._turn_anchor = self._steady_time = 0.
        self.state = 'UNKNOWN'
        self._quiet = self._conflict = self._remaining = 0.

    def add_measurement(self, gyro, accel):
        rate, force = hypot(*gyro), hypot(*accel)
        if not isfinite(rate) or not isfinite(force):
            self._history.clear()
            self._sum_rate = self._sum_square = self._sum_force = 0.
            self.reset_evidence()
            return
        if len(self._history) == self.window_size:
            w, a = self._history.popleft()
            self._sum_rate -= w
            self._sum_square -= w*w
            self._sum_force -= a
        self._history.append((rate, force))
        self._sum_rate += rate
        self._sum_square += rate*rate
        self._sum_force += force
        self._rate, self._force = rate, force

    def consistent_window(self):
        n = self.window_size
        return (len(self._history) == n
                and self._sum_square/n - (self._sum_rate/n)**2 < self.gyro_var_threshold
                and abs(self._sum_force/n - self.gravity) < .3)

    def is_stationary(self):
        return self.state == 'STATIONARY'

    def allow_update(self, dt, flow):
        """One decision per physical sample. Missing flow never implies rest."""
        if (flow is None or not isfinite(flow) or flow < 0 or not isfinite(dt)
                or not 0 < dt <= .05 or len(self._history) < self.window_size):
            self.reset_evidence()
            return False
        turning = self._rate > self.quiet_rate
        disturbed = abs(self._force - self._sum_force/self.window_size) > self.quiet_force
        if self._quiet >= self.dwell and (turning or disturbed):
            self._remaining = self.release
        # A nearly constant turn has little rate variance. Track its
        # duration independently of both the variance test and flow.
        if not turning or abs(self._rate - self._turn_anchor) > self.steady_band:
            self._turn_anchor = self._rate
            self._steady_time = 0.
        if turning:
            self._steady_time += dt
        inhibit = self._remaining > 0
        self._remaining = max(0., self._remaining - dt)
        eligible = flow < self.flow_limit and self.consistent_window()
        conflict = turning or flow > .5*self.flow_limit
        self._quiet = self._quiet + dt if eligible and not conflict and not disturbed else 0.
        self._conflict = self._conflict + dt if eligible and conflict else 0.
        if (not eligible or inhibit or self._steady_time >= self.release
                or self._conflict >= self.dwell or self._rate > self.max_rate):
            self.state = 'MOVING'
            return False
        self.state = 'STATIONARY' if self._quiet >= self.dwell else 'UNCERTAIN'
        return True

    def get_pseudo_measurement(self, state_dim: int, imu_dim: int = 15):
        """Build ZUPT pseudo-measurement: v_GI = 0"""
        H = np.zeros((3, state_dim))
        H[0:3, 6:9] = np.eye(3)
        r = np.zeros(3)
        R_noise = np.eye(3) * self.zupt_noise**2
        return H, r, R_noise
