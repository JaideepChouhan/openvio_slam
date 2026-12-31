"""Fixed-view scale recovery, independent of replay recordings."""
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.estimator.attitude_anchor import AttitudeAnchor
from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.state import VIOState
from openvio_slam.estimator.visual_velocity import VisualVelocity
from openvio_slam.map.triangulator import Triangulator


def test_reference_displacement_removes_rotation_and_checks_support():
    K = np.array([[510., 0., 320.], [0., 520., 240.], [0., 0., 1.]])
    anchor = AttitudeAnchor(K, np.eye(3))
    anchor.reference_GC = np.eye(3)
    p = np.mgrid[45:280:30, 40:210:30].reshape(2, -1).T
    anchor.points = p
    rot = Rotation.from_rotvec([.02, -.03, .08]).as_matrix()
    d = np.array([.035, -.02, .09])
    world = anchor.inverse @ np.c_[p, np.ones(len(p))].T
    image = anchor.K @ rot.T @ (world-d[:, None])
    q = (image[:2]/image[2]).T
    anchor.pair = p, q
    displacement, ratio = anchor.fraction(rot)
    np.testing.assert_allclose(displacement, d, atol=1e-10)
    assert ratio == pytest.approx((1-d[2])/rot[2, 2])
    anchor.pair = p[:20], q[:20]
    assert anchor.fraction(rot) is None
    anchor.pair = p, np.roll(q, 7, axis=0)
    assert anchor.fraction(rot) is None
    anchor.pair = p, p+np.array([120., 0.])
    assert anchor.fraction(np.eye(3)) is None


def test_refresh_is_startup_only_and_single_use():
    anchor = AttitudeAnchor(np.eye(3), np.eye(3))
    anchor.reference = object()
    assert not anchor.refresh_startup(0)
    anchor.check_ns = 1_500_000_000
    anchor._misses = 4
    assert not anchor.refresh_startup(1_550_000_000)
    assert anchor.refresh_startup(1_800_000_000)
    assert anchor.reference is None
    anchor._misses = 4
    assert not anchor.refresh_startup(3_000_000_000)
    late = AttitudeAnchor(np.eye(3), np.eye(3))
    late.refresh_startup(0)
    late._misses = 4
    late.check_ns = 5_000_000_000
    assert not late.refresh_startup(6_000_000_000)


def test_recovery_requires_motion_and_fresh_pairs_and_does_not_modify_filter():
    state = VIOState(max_window_size=4)
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    anchor = SimpleNamespace(PERIOD_NS=300_000_000, reference=True, check_ns=None,
                             refresh_startup=lambda ns: False, update=lambda *args: np.eye(3),
                             displacement=lambda *args: None)
    motion = MetricMotion(state, obs, SimpleNamespace(min_depth_m=.35, max_depth_m=1.5),
                          0, attitude_anchor=anchor, position_anchor=True, view_recovery=True)

    def check(depth=None, match=True, missing=False, step=0.):
        ns = motion.ns+300_000_000
        state.augment_with_camera(ns, obs.ic, obs.arm)
        anchor.check_ns = ns
        anchor.fraction = lambda _: (np.array([.1, 0., 0.]), .9) if match else None
        obs.step = None if missing else np.array([step, 0., 0.])
        obs.lever_step = np.zeros(3)
        obs.fit.clear()
        if depth:
            obs.fit.append((ns, 1., depth, depth**2))
        motion.update(ns, state, SimpleNamespace(depth_m=depth) if depth else None)

    check()
    check(.9)
    assert motion._reference_depth is None
    check(.9)
    assert motion._reference_depth == pytest.approx(1.)
    check()
    assert not motion.active and not motion.recovered
    assert motion.cameras(state) == []
    state.p_GI[0] = .04
    for _ in range(4):
        check()
    assert motion.recovered and not motion.active
    assert motion.position[0] > .04
    np.testing.assert_array_equal(motion.velocity, np.zeros(3))
    np.testing.assert_array_equal(state.p_GI, [.04, 0., 0.])
    check(step=.01)
    views = motion.cameras(state)
    assert len(views) >= 2 and all(v.frame_id > 1_200_000_000 for v in views)
    np.testing.assert_allclose(views[-1].p_GC, motion.position)
    np.testing.assert_allclose(views[-1].p_GC-views[-2].p_GC, [.009, 0., 0.])
    np.testing.assert_array_equal(state.camera_window[-1].p_GC, state.camera_window[-2].p_GC)
    check(match=False)
    assert not motion.recovered
    assert not motion.window and motion.cameras(state) == []
    check()
    assert not motion.recovered
    check()
    assert motion.recovered
    check(missing=True)
    assert not motion.recovered
    for _ in range(52):
        check(match=False)
    assert motion._reference_depth is None
    check()
    check()
    assert not motion.recovered


def test_triangulation_audit_counts_passes_without_changing_geometry():
    from collections import Counter

    rotations = np.tile(np.eye(3), (3, 1, 1))
    centers = np.array([[0., 0., 0.], [.1, 0., 0.], [.2, 0., 0.]])
    tracks = np.zeros((3, 3, 2))
    tracks[0, :, 0] = -centers[:, 0]
    tracks[1, :, 0] = centers[:, 0]
    counts = Counter()
    actual = Triangulator.triangulate_tracks(rotations, centers, tracks, audit=counts)
    expected = Triangulator.triangulate_tracks(rotations, centers, tracks)
    for a, b in zip(actual, expected):
        np.testing.assert_array_equal(a, b)
    assert counts == dict(visible=3, parallax=2, finite=2, positive_depth=1, in_front=1, reprojection=1)
