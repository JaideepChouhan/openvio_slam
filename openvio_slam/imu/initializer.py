"""Stationary IMU initialization using one continuous, time-weighted window."""
import numpy as np

from ..utils.quaternion import rot_to_quat
from ..utils.so3 import exp_map


class VIOInitializer:
    """Estimate tilt and residual gyro bias. The camera must confirm stillness.

    At rest, f_I = R_GI.T @ [0, 0, g] + b_a. A single orientation cannot
    identify a general accelerometer bias, heading or monocular motion scale.
    """

    def __init__(self, config):
        self.static_duration = config.get('static_init_duration', 2.)
        self.static_max_rate = config.get('static_max_rate', .05)
        self.max_accel_std = config.get('static_max_accel_std', .10)
        self.gravity = config.get('gravity', 9.81)
        self.condition_on_gravity = config.get('condition_on_gravity', False)
        if not isinstance(self.condition_on_gravity, bool):
            raise ValueError("condition_on_gravity must be boolean")
        for value in (self.static_duration, self.static_max_rate,
                      self.max_accel_std, self.gravity):
            if not np.isfinite(value) or value <= 0:
                raise ValueError("Invalid stationary initialization limits")
        self.generation = 0
        self.reset()

    def reset(self):
        self.generation += 1
        self._static_done = False
        self._confirmed = False
        self._static_time = self._bias_age = self._scatter = 0.
        self._gyro = np.zeros(3)
        self._accel = np.zeros(3)

    def add_imu_measurement(self, gyro, accel, dt):
        gyro = np.asarray(gyro, dtype=float)
        accel = np.asarray(accel, dtype=float)
        if (not np.isfinite(dt) or dt <= 0 or not np.isfinite(gyro).all()
                or not np.isfinite(accel).all() or np.linalg.norm(gyro) > self.static_max_rate):
            self.reset()
            return
        if self._static_done:
            # Motion between the end of averaging and camera confirmation
            # invalidates the zero-velocity prior.
            if np.linalg.norm(accel - self._accel) > 3 * self.max_accel_std:
                self.reset()
                return
            self._bias_age += dt
            if self._bias_age > max(1., self.static_duration):
                self.reset()
            return
        self._static_time += dt
        weight = dt / self._static_time
        self._gyro += weight * (gyro - self._gyro)
        delta = accel - self._accel
        self._accel += weight * delta
        self._scatter += dt * (delta @ (accel - self._accel))
        if self._static_time >= self.static_duration:
            if (abs(np.linalg.norm(self._accel) - self.gravity) > .3 or
                    self._scatter / self._static_time > self.max_accel_std**2):
                self.reset()
            else:
                self._static_done = True

    @property
    def ready(self):
        return self._static_done

    def confirm_stationary(self, stationary):
        if not stationary:
            self.reset()
        else:
            self._confirmed = self._static_done

    def is_initialized(self):
        return self._confirmed

    def get_initial_state(self):
        if not self._confirmed:
            raise RuntimeError("Initialization not complete yet")
        x, y, z = self._accel
        roll = np.arctan2(y, z)
        pitch = np.arctan2(-x, np.hypot(y, z))
        rotation = exp_map(np.array([0., pitch, 0.])) @ exp_map(np.array([roll, 0., 0.]))
        state = dict(q_GI=rot_to_quat(rotation), p_GI=np.zeros(3), v_GI=np.zeros(3),
                     b_g=self._gyro.copy(), b_a=np.zeros(3), scale=None,
                     gyro_average_s=self._static_time, gyro_average_age_s=self._bias_age)
        if self.condition_on_gravity:
            state['stationary_specific_force'] = self._accel.copy()
        return state
