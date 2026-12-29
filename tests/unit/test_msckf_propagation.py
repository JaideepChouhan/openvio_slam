"""
tests/unit/test_msckf_propagation.py
================================
Tests for MSCKF IMU propagation invariants.
Run: python3 -m pytest tests/unit/test_msckf_propagation.py -v
"""
import numpy as np
import pytest
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..'))

from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.estimator.state import VIOState
from openvio_slam.frontend.undistortion import PinholeCameraModel


def make_msckf():
    config = {'window_size': 5, 'gyro_noise': 1e-4, 'accel_noise': 1e-3,
              'gyro_bias_walk': 1e-6, 'accel_bias_walk': 1e-5,
              'gravity': 9.81, 'pixel_noise': 1.0}
    cam = PinholeCameraModel({'fx':500.,'fy':500.,'cx':320.,'cy':240.,
                              'dist':[0,0,0,0,0],'width':640,'height':480})
    return MSCKF(config, cam, {'R_IC': np.eye(3), 'p_IC': np.zeros(3)})


class TestMSCKFPropagation:

    def test_covariance_grows(self):
        msckf = make_msckf()
        trace_init = np.trace(msckf.state.P)
        g = 9.81
        for _ in range(100):
            msckf.propagate(np.zeros(3), np.array([0,0,g]), 0.005)
        assert np.trace(msckf.state.P) > trace_init

    def test_stationary_stays_at_origin(self):
        msckf = make_msckf()
        g = 9.81
        for _ in range(400):
            msckf.propagate(np.zeros(3), np.array([0,0,g]), 0.005)
        assert np.linalg.norm(msckf.state.p_GI) < 0.001, \
            f"Drifted {np.linalg.norm(msckf.state.p_GI)*100:.2f}cm"

    def test_covariance_stays_positive_definite(self):
        msckf = make_msckf()
        np.random.seed(0)
        for step in range(200):
            msckf.propagate(np.random.randn(3)*0.1,
                            np.array([0,0,9.81])+np.random.randn(3)*0.1, 0.005)
            if step % 20 == 0:
                P = msckf.state.P
                assert np.allclose(P, P.T, atol=1e-8)
                assert np.all(np.linalg.eigvalsh(P) > -1e-10)

    def test_augmentation_expands_state(self):
        msckf = make_msckf()
        dim_before = msckf.state.state_dim
        msckf.augment_state(frame_id=1)
        assert msckf.state.state_dim == dim_before + VIOState.CAM_DIM

    def test_window_size_limit(self):
        msckf = make_msckf()   # window_size=5
        for i in range(10):
            msckf.augment_state(frame_id=i)
        assert msckf.state.n_cameras <= msckf.state.max_window


@pytest.mark.parametrize("clones", [0, 1, 5])
def test_block_covariance_matches_dense(clones):
    rng = np.random.default_rng(481)
    f = make_msckf()
    for i in range(clones):
        f.augment_state(i)
    n = f.state.state_dim
    A = rng.normal(size=(n, n))
    f.state.P = A @ A.T
    F = np.eye(15) + rng.normal(scale=.01, size=(15, 15))
    Q = np.eye(15) * 1e-6
    Phi = np.eye(n)
    Phi[:15, :15] = F
    expected = Phi @ f.state.P @ Phi.T
    expected[:15, :15] += Q
    f._propagate_covariance(F, Q)
    np.testing.assert_allclose(f.state.P, expected, atol=1e-12, rtol=1e-12)


def test_velocity_correction_matches_dense_joseph():
    rng = np.random.default_rng(211)
    fast, dense = make_msckf(), make_msckf()
    for i in range(45):
        gyro = rng.normal(scale=.3, size=3)
        accel = rng.normal(scale=.4, size=3) + [0., 0., 9.81]
        for f in (fast, dense):
            f.propagate(gyro, accel, .01)
            if i % 4 == 0:
                f.augment_state(i)
        H = np.eye(3, dense.state.state_dim, k=6)
        R = np.eye(3) * .05**2
        dense._kalman_update(H, -dense.state.v_GI, R)
        fast.update_zero_velocity(.05)
        a, b = fast.state, dense.state
        for attr in ('P', 'p_GI', 'v_GI', 'q_GI', 'b_g', 'b_a'):
            np.testing.assert_allclose(getattr(a, attr), getattr(b, attr),
                                       atol=1e-12, rtol=1e-12)
        np.testing.assert_allclose(a.P, a.P.T, atol=1e-12)
        assert np.linalg.eigvalsh(a.P).min() > -1e-12


def test_translating_camera_accepts_feature_and_corrects_velocity():
    from types import SimpleNamespace

    f = make_msckf()
    f.state.v_GI[0] = 1.
    observations = []
    for i in range(5):
        # True motion is 10 cm/frame along X. Inject a lateral acceleration error.
        for _ in range(10):
            f.propagate(np.zeros(3), np.array([0., .02, 9.81]), .01)
        f.augment_state(i)
        observations.append((i, np.array([(.4 - .1 * (i + 1)) / 3., .1 / 3.])))
    track = SimpleNamespace(observations=observations)
    assert f._process_feature(track) is not None
    before = abs(f.state.v_GI[1])
    f.update_with_features([track])
    assert abs(f.state.v_GI[1]) < before


def test_camera_clone_covariance_matches_right_error_finite_differences():
    from openvio_slam.utils.so3 import exp_map, log_map
    from openvio_slam.utils.quaternion import rot_to_quat

    state = VIOState()
    state.q_GI = rot_to_quat(exp_map(np.array([.34, -.13, .77])))
    state.p_GI = np.array([.62, -.23, .4])
    mount = exp_map(np.array([2.1, -.11, 2.23]))
    arm = np.array([.1, -.018, .05])
    state.augment_with_camera(0, mount, arm)
    # Use a dense covariance to test the cross blocks with earlier clones.
    rng = np.random.default_rng(471)
    factor = rng.normal(size=(state.state_dim, state.state_dim))
    prior = state.P = factor @ factor.T
    state.augment_with_camera(1, mount, arm)
    nominal = state.camera_window[-1]

    def cloned_error(delta):
        perturbed = VIOState()
        perturbed.q_GI = state.q_GI.copy()
        perturbed.p_GI = state.p_GI.copy()
        perturbed.apply_error_state(delta[:15])
        perturbed.augment_with_camera(1, mount, arm)
        cam = perturbed.camera_window[-1]
        return np.r_[log_map(nominal.R_GC.T @ cam.R_GC), cam.p_GC - nominal.p_GC]

    eps = 1e-5
    jac = np.column_stack([(cloned_error(d) - cloned_error(-d)) / (2*eps)
                           for d in eps * np.eye(len(prior))])
    transform = np.vstack([np.eye(len(prior)), jac])
    np.testing.assert_allclose(state.P, transform @ prior @ transform.T, atol=1e-8, rtol=0)
