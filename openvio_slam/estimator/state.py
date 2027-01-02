"""
estimator/state.py
==================
The MSCKF state vector and covariance matrix.

Error-state formulation: separate nominal state from error-state covariance.
The Kalman filter only touches the covariance and computes corrections.
The nominal state is corrected in the "apply error-state" step.
"""

import numpy as np
from functools import lru_cache
from dataclasses import dataclass
from typing import List
from ..utils.quaternion import apply_rotation_errors, quat_to_rot, quat_normalize, quat_multiply, quat_exp
from ..utils.so3 import hat, right_jacobians


@dataclass
class CameraState:
    """One camera pose in the MSCKF sliding window."""
    frame_id: int
    q_GC: np.ndarray   # shape (4,) world<-camera rotation
    p_GC: np.ndarray   # shape (3,) position in world frame

    @property
    def R_GC(self) -> np.ndarray:
        return quat_to_rot(self.q_GC)


class VIOState:
    """
    Complete MSCKF state: IMU state + sliding window of camera poses.

    Error-state dimension:
        IMU:    15  (delta_theta:3, delta_p:3, delta_v:3, delta_b_g:3, delta_b_a:3)
        Camera: 6 x N_cameras
    """

    IMU_DIM = 15
    CAM_DIM = 6

    def __init__(self, max_window_size: int = 20):
        self.max_window = max_window_size

        self.q_GI = np.array([1, 0, 0, 0], dtype=float)
        self.p_GI = np.zeros(3, dtype=float)
        self.v_GI = np.zeros(3, dtype=float)
        self.b_g  = np.zeros(3, dtype=float)
        self.b_a  = np.zeros(3, dtype=float)

        self.camera_window: List[CameraState] = []

        P_init = np.zeros((self.IMU_DIM, self.IMU_DIM))
        P_init[0:3,   0:3]   = np.eye(3) * (0.01)**2
        P_init[3:6,   3:6]   = np.eye(3) * (0.01)**2
        P_init[6:9,   6:9]   = np.eye(3) * (0.1)**2
        P_init[9:12,  9:12]  = np.eye(3) * (0.01)**2
        P_init[12:15, 12:15] = np.eye(3) * (0.1)**2
        self.P = P_init

    @property
    def n_cameras(self) -> int:
        return len(self.camera_window)

    @property
    def state_dim(self) -> int:
        return self.IMU_DIM + self.CAM_DIM * self.n_cameras

    @property
    def R_GI(self) -> np.ndarray:
        return quat_to_rot(self.q_GI)

    def get_camera_state(self, idx: int) -> CameraState:
        return self.camera_window[idx]

    def align_heading(self, yaw):
        """Rotate the active world frame about the current IMU, preserving gravity.

        A fixed coordinate change, conditional on an external alignment.
        Right attitude errors and sensor biases stay in their local axes.
        World position and velocity errors (including clone positions)
        transform on both sides of P. Never add information for reused pixels.
        """
        if not np.isfinite(yaw):
            raise ValueError('Heading correction must be finite')
        if yaw == 0.:
            return
        c, s = np.cos(yaw), np.sin(yaw)
        q = np.array([np.cos(.5*yaw), 0., 0., np.sin(.5*yaw)])
        rot = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        self.q_GI = quat_multiply(q, self.q_GI)
        self.v_GI = rot @ self.v_GI
        for cam in self.camera_window:
            cam.q_GC = quat_multiply(q, cam.q_GC)
            cam.p_GC = self.p_GI + rot @ (cam.p_GC - self.p_GI)
        # Rotate just the XY rows/columns instead of two dense products.
        starts = [3, 6, *range(self.IMU_DIM + 3, self.state_dim, self.CAM_DIM)]
        rows = np.asarray(starts)[:, None] + np.arange(2)
        self.P[rows] = rot[:2, :2] @ self.P[rows]
        self.P[:, rows] = self.P[:, rows] @ rot[:2, :2].T

    def augment_with_camera(self, frame_id: int, R_IC: np.ndarray, p_IC: np.ndarray):
        """Add current IMU pose as a new camera state."""
        from ..utils.quaternion import rot_to_quat

        R_GI = self.R_GI
        R_GC = R_GI @ R_IC
        p_GC = self.p_GI + R_GI @ p_IC
        q_GC = rot_to_quat(R_GC)

        new_cam = CameraState(frame_id=frame_id, q_GC=q_GC, p_GC=p_GC)
        self.camera_window.append(new_cam)

        old_dim = self.IMU_DIM + self.CAM_DIM * (self.n_cameras - 1)
        new_dim = old_dim + self.CAM_DIM

        J = np.zeros((self.CAM_DIM, old_dim))
        # apply_error_state right-multiplies both orientations. The IMU
        # error is local to I, the clone error is local to C, and position
        # is additive in G. Differentiate R_GI Exp(dtheta_I) before R_IC.
        J[0:3, 0:3] = R_IC.T
        J[3:6, 0:3] = -R_GI @ hat(p_IC)
        J[3:6, 3:6] = np.eye(3)

        P_old = self.P
        P_new = np.zeros((new_dim, new_dim))
        P_new[:old_dim, :old_dim] = P_old
        P_new[:old_dim, old_dim:] = P_old @ J.T
        P_new[old_dim:, :old_dim] = J @ P_old
        P_new[old_dim:, old_dim:] = J @ P_old @ J.T
        self.P = P_new

    def clear_camera_window(self):
        """Marginalize every camera clone, retaining the full IMU covariance."""
        self.camera_window.clear()
        self.P = self.P[:self.IMU_DIM, :self.IMU_DIM].copy()

    def remove_oldest_camera(self) -> CameraState:
        """Remove the oldest camera state and corresponding rows/cols from P."""
        if not self.camera_window:
            raise RuntimeError("No cameras to remove")

        removed = self.camera_window.pop(0)
        idx = self.IMU_DIM
        keep = list(range(idx)) + list(range(idx + self.CAM_DIM,
                                              self.state_dim + self.CAM_DIM))
        self.P = self.P[np.ix_(keep, keep)]
        return removed

    @classmethod
    @lru_cache(maxsize=32)
    def _rotation_rows(cls, n_cameras):
        starts = np.arange(n_cameras + 1) * cls.CAM_DIM + (cls.IMU_DIM - cls.CAM_DIM)
        starts[0] = 0
        rows = starts[:, None] + np.arange(3)
        rows.flags.writeable = False
        return rows

    def apply_error_state(self, delta_x: np.ndarray):
        self._apply_correction(delta_x, delta_x[self._rotation_rows(self.n_cameras)])

    def _apply_correction(self, delta_x, angles):
        """Apply error-state correction to the nominal state."""
        if self.camera_window:
            # IMU and clones all use right Hamilton increments.
            rotations = apply_rotation_errors(
                [self.q_GI, *(cam.q_GC for cam in self.camera_window)], angles)
            self.q_GI = rotations[0]
        else:
            self.q_GI = quat_normalize(quat_multiply(self.q_GI, quat_exp(angles[0])))
        self.p_GI = self.p_GI + delta_x[3:6]
        self.v_GI = self.v_GI + delta_x[6:9]
        self.b_g  = self.b_g  + delta_x[9:12]
        self.b_a  = self.b_a  + delta_x[12:15]

        if not self.camera_window:
            return
        errors = delta_x[self.IMU_DIM:].reshape(self.n_cameras, self.CAM_DIM)
        for cam, q, dp in zip(self.camera_window, rotations[1:], errors[:, 3:]):
            cam.q_GC = q
            cam.p_GC = cam.p_GC + dp

    def inject_correction(self, delta, posterior):
        """Recenter right errors on the corrected IMU and camera attitudes."""
        rows = self._rotation_rows(self.n_cameras)
        angles = delta[rows]
        self._apply_correction(delta, angles)
        # d Log(Exp(-delta) Exp(delta+e)) / de at e=0 is J_r(delta).
        # Transform both sides, including all cross-covariances, in blocks.
        reset = right_jacobians(angles)
        posterior[rows] = reset @ posterior[rows]
        posterior.T[rows] = reset @ posterior.T[rows]
        self.P = posterior

    def symmetrize_covariance(self):
        """Force P to be symmetric. Call every ~10 frames."""
        self.P = (self.P + self.P.T) / 2.0

    def initialize_from(self, init_state: dict):
        """Set state from initialization result."""
        self.q_GI = init_state['q_GI']
        self.p_GI = init_state.get('p_GI', np.zeros(3))
        self.v_GI = init_state.get('v_GI', np.zeros(3))
        self.b_g  = init_state.get('b_g',  np.zeros(3))
        self.b_a  = init_state.get('b_a',  np.zeros(3))
