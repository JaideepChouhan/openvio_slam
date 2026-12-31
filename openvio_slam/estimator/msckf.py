"""
estimator/msckf.py
==================
The MSCKF filter core: propagation, augmentation, and update.

Key papers:
    Mourikis & Roumeliotis, "A Multi-State Constraint Kalman Filter
    for Vision-aided Inertial Navigation", ICRA 2007.

This implementation adds:
    - Right-error propagation and covariance reset after corrections
    - Ground-robot constraints (ZUPT + planar)
    - Chi-squared outlier rejection
"""

from functools import lru_cache

import numpy as np
from scipy.stats import chi2

from .state import VIOState
from ..utils.so3 import hat, increment_and_jacobian
from ..utils.quaternion import rot_to_quat
from ..map.triangulator import Triangulator


@lru_cache(maxsize=256)
def _nis_limit(confidence, dof):
    return float(chi2.ppf(confidence, df=dof))


_ATTITUDE_BIAS = np.r_[0:3, 9:12]


def _attitude_gain(gain, cross, residual, confidence):
    """Huber bound on the predicted attitude and gyro-bias correction.

    For the optimal gain K, K S = P H.T = cross. Hence the covariance
    of the six proposed corrections is B S B.T = B cross[rows].T,
    where B selects six rows of K. Small batches can have rank below six.
    """
    b = gain[_ATTITUDE_BIAS]
    cov = b @ cross[_ATTITUDE_BIAS].T
    values, basis = np.linalg.eigh((cov + cov.T) * .5)
    keep = values > max(values[-1] * 1e-10, 1e-22)
    rank = int(keep.sum())
    if not rank:
        return gain
    components = basis[:, keep].T @ (b @ residual)
    score = np.sum(components**2 / values[keep])
    limit = _nis_limit(confidence, rank)
    if score <= limit:
        return gain

    # u.T r = u.T S u = score. Scale just this innovation direction
    # across the complete state, preserving all orthogonal information.
    u = (basis[:, keep] @ (components / values[keep])) @ b
    weight = np.sqrt(limit / score)
    return gain - ((1 - weight) / score) * np.outer(cross @ u, u)


class MSCKF:
    """
    Multi-State Constraint Kalman Filter.
    Thread safety: NOT thread-safe. Coordinate externally.
    """

    def __init__(self, config: dict, camera_model, extrinsic: dict):
        self.config  = config
        self.camera  = camera_model
        self.R_IC    = np.asarray(extrinsic['R_IC'], dtype=float)
        self.p_IC    = np.asarray(extrinsic['p_IC'], dtype=float)

        self.state        = VIOState(max_window_size=config.get('window_size', 20))
        self.triangulator = Triangulator()
        self._frame_count = 0

        self.sigma_g  = config.get('gyro_noise',      0.005)
        # A stationary average does not include motion-model errors.
        self.static_gyro_noise = config.get('static_gyro_noise', self.sigma_g)
        if ('static_gyro_noise' in config and
                (type(self.static_gyro_noise) not in (float, int)
                 or not np.isfinite(self.static_gyro_noise) or self.static_gyro_noise <= 0)):
            raise ValueError('static_gyro_noise must be finite and positive')
        self.sigma_a  = config.get('accel_noise',     0.05)
        self.sigma_bg = config.get('gyro_bias_walk',  0.0001)
        self.sigma_ba = config.get('accel_bias_walk', 0.001)
        self.gravity  = np.array([0, 0, -config.get('gravity', 9.81)])

        self.force_at_endpoint = config.get('force_at_endpoint', False)
        if not isinstance(self.force_at_endpoint, bool):
            raise ValueError('force_at_endpoint must be boolean')

        # G rotates isotropic accelerometer noise by R. R I R.T = I, so
        # G Q G.T is constant for the current per-sensor scalar noise model.
        self._noise_rate = np.diag(np.repeat(
            [self.sigma_g**2, 0., self.sigma_a**2, self.sigma_bg**2, self.sigma_ba**2], 3))
        self._transition = np.eye(self.state.IMU_DIM)
        self._eye3 = np.eye(3)

        sigma_px = config.get('pixel_noise', 1.0)
        self.confidence = config.get('chi2_threshold', .95)
        if not 0 < self.confidence < 1 or not np.isfinite(sigma_px) or sigma_px <= 0:
            raise ValueError("Need positive pixel noise and chi2_threshold in (0, 1)")
        self.visual_batches = 0
        self.rejected_batches = 0
        self.fused_tracks = 0
        # Convert residuals and both Jacobians to pixels before null-space
        # elimination. Isotropic pixel noise is anisotropic in normalized space.
        self._pixel_scale = np.array([camera_model.fx, camera_model.fy])
        self.meas_noise = sigma_px**2
        self.attitude_confidence = config.get('attitude_confidence', .99)
        if not 0 < self.attitude_confidence <= 1:
            raise ValueError("attitude_confidence must be in (0, 1]")
        # The six selected rows depend on the camera-to-IMU transform.
        # Reweighting with the known placeholder regressed recorded turns.
        if extrinsic.get('placeholder', False):
            self.attitude_confidence = 1.
        self.limited_batches = 0

    def initialize_from(self, initial):
        """Transfer the stationary estimates to a fresh filter."""
        self.state.initialize_from(initial)
        duration = initial.get('gyro_average_s', 0.)
        if duration > 0:
            # A time average of white noise has variance density² / T.
            # Bias random walk contributes T/3 relative to its window mean,
            # then ages until the first filter frame.
            age = initial.get('gyro_average_age_s', 0.)
            variance = self.static_gyro_noise**2 / duration + self.sigma_bg**2 * (duration/3 + age)
            self.state.P[9:12, 9:12] = np.eye(3) * variance

            if 'stationary_specific_force' in initial:
                self._condition_on_gravity(initial['stationary_specific_force'], duration, age)

    def _condition_on_gravity(self, mean, duration, age):
        """Condition a fresh isotropic bias prior on one stationary average."""
        p = self.state.P
        g = np.linalg.norm(self.gravity)
        magnitude = np.linalg.norm(mean)
        n = mean / magnitude
        radial = np.outer(n, n)
        prior = p[12, 12]
        walk = self.sigma_ba**2
        # Variance of the noisy average, its covariance with the current
        # bias and variance of the current bias under Brownian evolution.
        average = prior + walk * duration / 3 + self.sigma_a**2 / duration
        cross = prior + walk * duration / 2
        current = prior + walk * (duration + age)
        # Only the radial component of the bias is observable.
        self.state.b_a = self.state.b_a + n * ((magnitude - g) * cross / average)
        p[12:15, 12:15] = current * self._eye3 - cross**2 / average * radial
        # Right attitude error: df = g [n]x dtheta + db + noise.
        # The tangent bias uncertainty also appears as tilt uncertainty.
        p[:3, :3] = p[0, 0] * radial + average / g**2 * (self._eye3 - radial)
        p[:3, 12:15] = hat(n) * (cross / g)
        p[12:15, :3] = p[:3, 12:15].T

    def renew_gyro_bias(self, mean, variance):
        """Replace a failed bias prior using independent stationary samples.

        This is a change-point reset. Marginalize the old bias without
        altering poses, velocity, other biases or the camera submatrix.
        Ordinary Kalman updates retain their full cross-covariances.
        """
        if (np.shape(mean) != (3,) or not np.isfinite(mean).all() or
                not np.isfinite(variance) or variance <= 0):
            raise ValueError("Invalid stationary bias prior")
        s = self.state
        s.b_g = np.array(mean, dtype=float)
        s.P[9:12, :] = 0.
        s.P[:, 9:12] = 0.
        s.P[9:12, 9:12] = self._eye3 * variance

    def propagate(self, gyro: np.ndarray, accel: np.ndarray, dt: float, *, stopped=False):
        """
        Propagate state forward using one IMU measurement.
        Called at IMU rate (~200 Hz).
        """
        s = self.state
        R = s.R_GI
        v = s.v_GI
        p = s.p_GI
        g = self.gravity

        omega = gyro  - s.b_g
        a_hat = accel - s.b_a

        # Nominal state propagation
        # A visually confirmed zero-rate interval does not integrate the
        # samples reserved for calibration. Its attitude transition is
        # independent of gyro bias. Keep a small residual uncertainty.
        if stopped:
            increment = self._eye3
        else:
            increment, jacobian = increment_and_jacobian(omega * dt)
        R_new = R @ increment
        # Timeline steps carry the right endpoint, even at split camera times.
        force_rotation = R_new if self.force_at_endpoint else R
        acceleration = force_rotation @ a_hat + g
        v_new = v + acceleration * dt
        p_new = p + v * dt + 0.5 * acceleration * dt**2

        s.q_GI = rot_to_quat(R_new)
        s.v_GI = v_new
        s.p_GI = p_new

        # Local (right) errors. At the endpoint, force depends on both the
        # transported attitude error and gyro bias through the increment.
        phi = self._transition
        phi[:3, :3] = increment.T
        phi[:3, 9:12] = 0. if stopped else -dt * jacobian
        dv_dtheta = -dt * (force_rotation @ hat(a_hat))
        if self.force_at_endpoint:
            phi[6:9, :3] = dv_dtheta @ phi[:3, :3]
            phi[6:9, 9:12] = dv_dtheta @ phi[:3, 9:12]
            phi[3:6, 9:12] = .5 * dt * phi[6:9, 9:12]
        else:
            phi[6:9, :3] = dv_dtheta
        phi[6:9, 12:15] = -dt * force_rotation
        phi[3:6, :3] = .5 * dt * phi[6:9, :3]
        phi[3:6, 6:9] = dt * self._eye3
        phi[3:6, 12:15] = .5 * dt * phi[6:9, 12:15]

        # Integrate white acceleration noise into both position and velocity.
        # Gyro and bias driving noise retain first-order discretization.
        noise = self._noise_rate * dt
        if stopped:
            noise[:3, :3] = self.static_gyro_noise**2 * dt * self._eye3
        noise[3:6, 3:6] = (self.sigma_a**2 * dt**3 / 3) * self._eye3
        noise[3:6, 6:9] = noise[6:9, 3:6] = (.5 * self.sigma_a**2 * dt**2) * self._eye3
        self._propagate_covariance(phi, noise)

    def _propagate_covariance(self, transition, noise):
        """The camera clones have identity dynamics and no process noise."""
        P = self.state.P
        d = self.state.IMU_DIM
        P[:d, :d] = transition @ P[:d, :d] @ transition.T + noise
        # Propagate both cross blocks, retaining even roundoff asymmetry.
        P[:d, d:] = transition @ P[:d, d:]
        P[d:, :d] = P[d:, :d] @ transition.T

    def update_zero_velocity(self, sigma):
        """Joseph correction with H selecting only velocity columns 6:9."""
        P = self.state.P
        variance = sigma ** 2
        S = P[6:9, 6:9] + variance * self._eye3
        K = np.linalg.solve(S.T, P[:, 6:9].T).T
        delta = K @ (-self.state.v_GI)
        # B = (I - KH) P. Keep both Joseph factors and the noise term.
        B = P - K @ P[6:9, :]
        posterior = B - B[:, 6:9] @ K.T + (variance * K) @ K.T
        self.state.inject_correction(delta, posterior)

    def augment_state(self, frame_id: int):
        """Add current IMU state as a new camera state. Called at camera rate."""
        self._frame_count += 1

        if self.state.n_cameras >= self.state.max_window:
            self.state.remove_oldest_camera()

        self.state.augment_with_camera(frame_id, self.R_IC, self.p_IC)

        if self._frame_count % 10 == 0:
            self.state.symmetrize_covariance()

    def update_with_features(self, marginalized_features: list):
        """
        MSCKF update using marginalized feature observations.
        For each feature: triangulate, build Jacobian, null-space project,
        chi-squared test, Kalman update.
        """
        if not marginalized_features or self.state.n_cameras < 2:
            return

        H_stack = []
        r_stack = []

        for result in self._process_features(marginalized_features):
            if result is not None:
                H_tilde, r_tilde = result
                H_stack.append(H_tilde)
                r_stack.append(r_tilde)

        if not H_stack:
            return

        H_all = np.vstack(H_stack)
        r_all = np.concatenate(r_stack)

        self.visual_batches += 1
        if self._visual_update(H_all, r_all):
            self.fused_tracks += len(H_stack)
        else:
            self.rejected_batches += 1

    def _visual_update(self, H, r):
        """Compress for the gain while retaining full joint innovation energy."""
        dof, n = H.shape
        tail_nis = 0.
        if dof > n:
            # QR of [H r] also returns the norm of the residual orthogonal
            # to Q[:, :n]. That component has zero gain but nonzero NIS.
            upper = np.linalg.qr(np.column_stack((H, r)), mode='r')
            H = upper[:n, :n]
            r = upper[:n, n]
            tail_nis = upper[n, n]**2 / self.meas_noise
        noise = np.eye(len(r)) * self.meas_noise
        return self._kalman_update(H, r, noise, gate_dof=dof, tail_nis=tail_nis)

    def _camera_poses(self):
        return {cam.frame_id: (i, (cam.R_GC, cam.p_GC))
                for i, cam in enumerate(self.state.camera_window)}

    def _process_feature(self, feat, cameras=None):
        """Project a single track for diagnostics."""
        return self._process_features([feat], cameras)[0]

    def _process_features(self, features, cameras=None):
        """Share camera geometry without changing the joint update's row order."""
        if cameras is None:
            cameras = self._camera_poses()
        groups = {}
        for index, feat in enumerate(features):
            visible = [(fid, xy) for fid, xy in feat.observations if fid in cameras]
            if len(visible) >= 3:
                frames, pixels = zip(*visible)
                groups.setdefault(frames, []).append((index, pixels))

        results = [None] * len(features)
        for frames, tracks in groups.items():
            # Cap temporary Jacobians independently of the detector's feature cap.
            for start in range(0, len(tracks), 16):
                chunk = tracks[start:start+16]
                indices, observations = zip(*chunk)
                try:
                    projections = self._project_tracks(cameras, frames, np.asarray(observations))
                except np.linalg.LinAlgError:
                    # Isolate a bad factorization without losing healthy neighbors.
                    if len(chunk) > 1:
                        for i in indices:
                            results[i] = self._process_feature(features[i], cameras)
                    continue
                for k, h, r in projections:
                    results[indices[k]] = self._gate_track(h, r)
        return results

    def _project_tracks(self, cameras, frames, observations):
        """Eliminate each landmark independently, sharing the list of clones."""
        indices, poses = zip(*(cameras[fid] for fid in frames))
        rotations = np.asarray([rot for rot, _ in poses]).transpose(0, 2, 1)
        centers = np.asarray([center for _, center in poses])
        keep, _, xyz = self.triangulator.triangulate_tracks(rotations, centers, observations)
        if not len(keep):
            return []
        count, views, _ = xyz.shape
        x, y, z = xyz.transpose(2, 0, 1)
        residual = (observations[keep] - xyz[..., :2] / z[..., None]) * self._pixel_scale
        projection = np.zeros((count, views, 2, 3))
        projection[..., 0, 0] = projection[..., 1, 1] = 1/z
        projection[..., 2] = -xyz[..., :2] / (z*z)[..., None]
        projection *= self._pixel_scale[:, None]
        skew = np.zeros((count, views, 3, 3))
        skew[..., 0, 1], skew[..., 0, 2] = -z, y
        skew[..., 1, 0], skew[..., 1, 2] = z, -x
        skew[..., 2, 0], skew[..., 2, 1] = -y, x
        landmark = projection @ rotations
        H = np.zeros((count, 2*views, self.state.state_dim))
        clones = H[:, :, self.state.IMU_DIM:].reshape(
            count, views, 2, self.state.n_cameras, self.state.CAM_DIM)
        rows = np.arange(views)
        clones[:, rows, :, indices, :3] = (projection @ skew).swapaxes(0, 1)
        clones[:, rows, :, indices, 3:] = -landmark.swapaxes(0, 1)
        Q, upper = np.linalg.qr(landmark.reshape(count, 2*views, 3), mode='complete')
        valid = np.linalg.matrix_rank(upper[:, :3]) == 3
        null = Q[:, :, 3:].swapaxes(1, 2)
        # Preserve the single-track matrix/vector contraction and gate order.
        return [(keep[i], null[i] @ H[i], null[i] @ residual[i].ravel())
                for i in np.flatnonzero(valid)]

    def _gate_track(self, H_tilde, r_tilde):
        # Chi-squared outlier test
        S = H_tilde @ self.state.P @ H_tilde.T + \
            np.eye(len(r_tilde)) * self.meas_noise
        gamma = r_tilde @ np.linalg.solve(S, r_tilde)
        dof   = len(r_tilde)
        if not np.isfinite(gamma) or gamma > _nis_limit(self.confidence, dof):
            return None

        return H_tilde, r_tilde

    def _kalman_update(self, H, r, R_noise, *, gate_dof=None, tail_nis=0.):
        """Test a visual batch before changing the nominal state or covariance."""
        if not np.isfinite(r).all() or not np.isfinite(H).all():
            return False
        P = self.state.P
        cross = P @ H.T
        S = H @ cross + R_noise
        if gate_dof is not None:
            # All tracks share the same uncertain poses. Separate gates miss
            # incompatible constraints on the same direction in state space.
            solved = np.linalg.solve(S.T, np.column_stack((cross.T, r)))
            nis = tail_nis + r @ solved[:, -1]
            if not np.isfinite(nis) or nis > _nis_limit(self.confidence, gate_dof):
                return False
            K = solved[:, :-1].T
            if self.attitude_confidence < 1:
                robust = _attitude_gain(K, cross, r, self.attitude_confidence)
                if robust is not K:
                    self.limited_batches += 1
                    K = robust
        else:
            K = np.linalg.solve(S.T, cross.T).T

        delta_x = K @ r
        n = self.state.state_dim
        # Joseph form uses the gain actually applied, including any
        # attenuation. P - K H P alone assumes the optimal linear gain.
        I_KH = np.eye(n) - K @ H
        posterior = I_KH @ P @ I_KH.T + K @ R_noise @ K.T
        self.state.inject_correction(delta_x, posterior)
        return True
