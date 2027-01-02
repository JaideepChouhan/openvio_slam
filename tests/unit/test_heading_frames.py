"""Relative yaw is a frame change. It cannot add information or robot motion."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.estimator.local_odometry import LocalOdometry
from openvio_slam.estimator.state import VIOState
from openvio_slam.utils.quaternion import rot_to_quat


@pytest.mark.parametrize('size', [0, 1, 12])
def test_heading_alignment_preserves_geometry_and_full_covariance(size):
    rng = np.random.default_rng(42 + size)
    s = VIOState()
    mount = Rotation.random(random_state=rng).as_matrix()
    for i in range(size):
        s.q_GI = rot_to_quat(Rotation.random(random_state=rng).as_matrix())
        s.p_GI = rng.normal(size=3)
        s.augment_with_camera(i, mount, rng.normal(size=3))
    s.v_GI, s.b_g, s.b_a = rng.normal(size=(3, 3))
    a = rng.normal(size=(s.state_dim, s.state_dim))
    s.P = a @ a.T
    attitude, pivot, vel = s.R_GI, s.p_GI.copy(), s.v_GI.copy()
    old = s.P.copy()
    biases = np.r_[s.b_g, s.b_a]
    relative = [(attitude.T @ c.R_GC, attitude.T @ (c.p_GC - pivot))
                for c in s.camera_window]
    yaw = -.67
    q = Rotation.from_euler('z', yaw).as_matrix()
    J = np.eye(s.state_dim)
    for start in [3, 6] + [18 + 6*i for i in range(size)]:
        J[start:start+3, start:start+3] = q
    s.align_heading(yaw)
    np.testing.assert_allclose(s.P, J @ old @ J.T, atol=1e-12)
    np.testing.assert_allclose(s.R_GI, q @ attitude, atol=1e-12)
    np.testing.assert_allclose(s.R_GI.T @ s.v_GI, attitude.T @ vel, atol=1e-12)
    np.testing.assert_array_equal(s.p_GI, pivot)
    np.testing.assert_array_equal(np.r_[s.b_g, s.b_a], biases)
    for cam, (r, p) in zip(s.camera_window, relative):
        np.testing.assert_allclose(s.R_GI.T @ cam.R_GC, r, atol=1e-12)
        np.testing.assert_allclose(s.R_GI.T @ (cam.p_GC-pivot), p, atol=1e-12)
    s.align_heading(-yaw)
    np.testing.assert_allclose(s.P, old, atol=1e-12)
    with pytest.raises(ValueError):
        s.align_heading(float('nan'))


def test_local_pose_composes_with_map_and_releases_without_a_jump():
    local = LocalOdometry()
    rng = np.random.default_rng(27)
    p = np.array([1., -2., .3])
    r = Rotation.random(random_state=rng).as_matrix()
    local.update(r, p, False)
    for _ in range(50):
        mapped = Rotation.random(random_state=rng).as_matrix()
        center = rng.normal(size=3)
        local.update(mapped, center, True)
        assert local.held
        np.testing.assert_array_equal(local.position, p)
        np.testing.assert_array_equal(local.rotation, r)
        Q, t = local.map_from_odom
        np.testing.assert_allclose(Q @ r, mapped, atol=1e-12)
        np.testing.assert_allclose(Q @ p + t, center, atol=1e-12)
    dx = np.array([.007, -.002, 0.])
    local.update(mapped, center + mapped @ dx, False)
    assert not local.held
    np.testing.assert_allclose(local.position, p + r @ dx, atol=1e-12)
    np.testing.assert_allclose(local.rotation, r, atol=1e-12)


def test_frame_audit_handles_reordering_and_rejects_missing_or_wrong_transforms():
    from tools.benchmarking.queue_stress import check_frames

    states = np.zeros((2, 10))
    states[:, 6] = 1.
    states[:, 0] = [1., 2.]
    half = np.sqrt(.5)
    transforms = {t: [1., 0., 0., half, 0., 0., half] for t in (1, 2)}
    mapped = {t: [1., t, 0., half, 0., 0., half] for t in (2, 1)}
    poses, _, _ = check_frames([1, 2], states, mapped, transforms)
    np.testing.assert_array_equal(poses[:, 1], [1., 2.])
    with pytest.raises(ValueError, match='timestamps'):
        check_frames([1, 2], states, mapped, {})
    transforms[1][0] += .01
    with pytest.raises(ValueError, match='composition'):
        check_frames([1, 2], states, mapped, transforms)


def test_repeated_reference_is_absolute_and_only_yaw_reaches_the_filter():
    from types import SimpleNamespace
    from openvio_slam.estimator.metric_motion import MetricMotion
    from openvio_slam.estimator.visual_velocity import VisualVelocity

    state = VIOState()
    body = Rotation.from_euler('xyz', [.1, -.2, .3]).as_matrix()
    state.q_GI = rot_to_quat(body)
    observer = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3), startup_s=.3)
    reference = SimpleNamespace(check_ns=None, reference=None)

    def anchor_update(ns, gray, inertial):
        np.testing.assert_allclose(inertial, body, atol=1e-12)
        return Rotation.from_rotvec(reference.offset).as_matrix() @ inertial

    reference.update = anchor_update
    motion = MetricMotion(state, observer, SimpleNamespace(max_depth_m=1.5), 0,
                          attitude_anchor=reference, position_anchor=True, align_heading=True)
    for i, heading in enumerate([.05, .05, -.035, 0.], 1):
        reference.offset = np.array([.01, -.02, heading])
        motion.update(i * 66_666_667, state, None)
        np.testing.assert_allclose(state.R_GI, Rotation.from_euler('z', heading).as_matrix() @ body,
                                   atol=1e-12)
        np.testing.assert_allclose(motion.rotation,
                                   Rotation.from_rotvec(reference.offset).as_matrix() @ body,
                                   atol=1e-12)
        np.testing.assert_allclose(motion.position, 0., atol=1e-12)
