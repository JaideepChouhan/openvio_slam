import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.estimator.visual_velocity import VisualVelocity, translation
from tools.velocity_report import score


POINTS = np.array([(x, y) for x in np.linspace(-.3, .3, 6)
                   for y in np.linspace(-.2, .2, 5)])


def test_derotate_and_solve_all_axes_with_bad_track():
    d = np.array([.02, .01, -.03])
    rotation = Rotation.from_rotvec([.05, -.04, .03]).as_matrix()
    rays = np.column_stack((POINTS, np.ones(len(POINTS))))
    current = (rays-d) @ rotation
    current = current[:, :2]/current[:, 2, None]
    current[0] += .04
    np.testing.assert_allclose(translation(POINTS, current, rotation), d, atol=1e-12)
    rotated = rays @ rotation
    np.testing.assert_allclose(translation(POINTS, rotated[:, :2]/rotated[:, 2, None],
                                           rotation), 0, atol=1e-12)


def test_degenerate_tracks_have_no_depth():
    for points in [POINTS[:9], POINTS*.001, POINTS*np.nan]:
        assert translation(points, points, np.eye(3)) is None


def simulate(accelerating=True):
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    ns = 0
    obs.observe(ns, POINTS, POINTS)
    samples = []
    v = .12
    for i in range(160):
        dt = [.041, .05, .049][i % 3]
        ns += round(dt*1e9)
        ax = .4*np.sin(i*.13) if accelerating else 0.
        # Simulate piecewise linear force samples with the observer's midpoint rule.
        a = ax if not i else (prev+ax)/2
        prev = ax
        dx = (v+.5*a*dt)*dt
        v += a*dt
        obs.integrate(np.zeros(3), np.array([ax, 0., 9.81]), dt)
        sample = obs.observe(ns, POINTS, POINTS-[dx/1.7, 0.])
        if sample:
            samples.append(sample)
    return obs, ns, samples


def test_constant_velocity_cannot_determine_scale():
    assert not simulate(False)[2]


def test_varying_intervals_cancel_gravity_and_recover_depth():
    obs, ns, samples = simulate()
    assert len(samples) >= 4
    for sample in samples:
        assert sample.depth_m == pytest.approx(1.7)
        assert sample.coherence == pytest.approx(1.)
        np.testing.assert_allclose(sample.body_mps[1:], 0, atol=1e-12)
    obs.integrate(np.zeros(3), np.zeros(3), .04)
    assert obs.observe(ns+40_000_000, POINTS[:0], POINTS[:0]) is None
    assert not obs.blocks and obs.fit
    assert obs.observe(ns+400_000_000, POINTS, POINTS) is None
    assert not obs.fit


def test_score_compensates_lever_and_uses_exact_windows():
    times = np.arange(3)*1_000_000_000
    wi = Rotation.from_euler('z', [0, 45, 90], degrees=True)
    ic = Rotation.from_euler('y', 15, degrees=True)
    arm = np.array([.2, .1, 0.])
    wc = wi*ic
    pc = wi.apply(arm) + np.array([[0, 0, 0], [0, 1, 0], [0, 2, 0]])
    board = -wc.inv().apply(pc)
    states = np.zeros((3, 10))
    states[:, 4] = 1
    states[:, [7, 8, 9, 6]] = wi.as_quat()
    trace = dict(image_ns=times, states=states, visual_mps=np.array([[1., 0., 0.]]),
                 depth_m=np.array([1.]), velocity_ns=times[[0, 2]][None, :])
    result = score(trace, times, wc, board, ic, arm)
    for name in ['observer', 'msckf']:
        assert result[name]['rmse_mps'] < 1e-12
        assert result[name]['gain'] == pytest.approx(1.)
        assert result[name]['speed_ratio'] == pytest.approx(1.)
        assert result[name]['alignment'] == pytest.approx(1.)
    assert score(trace, times+1, wc, board, ic, arm)['matched'] == 0


def test_observer_calibration_keeps_shared_imu_inputs_unchanged():
    from openvio_slam.imu.accel import AccelCalibration
    profile = AccelCalibration(dict(offset_mps2=[.5, 1., 2.], gain=2.))
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3), calibration=profile)
    a = np.array([1., 2., 3.])
    obs.integrate(np.zeros(3), a, .01)
    np.testing.assert_array_equal(a, [1., 2., 3.])
    np.testing.assert_allclose(obs.dv, [.01, .02, .02])


def test_reject_double_accel_correction(tmp_path):
    pytest.importorskip('rclpy')
    from unittest.mock import Mock
    import yaml
    from openvio_slam.ros.vio_node import OpenVIOSLAMNode
    profile = dict(offset_mps2=[0., 0., 0.], gain=1.)
    path = tmp_path / 'slam.yaml'
    path.write_text(yaml.safe_dump(dict(imu=dict(accel_calibration=profile),
                                        estimator=dict(visual_velocity=True,
                                                       visual_velocity_accel_calibration=profile))))
    node = Mock()
    node.get_parameter.return_value.value = str(path)
    with pytest.raises(ValueError, match='global or observer-only'):
        OpenVIOSLAMNode._load_config(node)


def test_rotation_about_imu_removes_camera_lever_velocity():
    # A rotation about the optical axis with a displaced camera produces
    # real parallax, even with zero IMU translation.
    arm = np.array([.2, .05, 0.])
    obs = VisualVelocity(np.eye(3), arm, np.zeros(3), block_s=.5)
    obs.observe(0, POINTS, POINTS)
    rays = np.column_stack((POINTS, np.ones(len(POINTS))))
    out = []
    for i in range(1, 151):
        old = obs.R
        obs.integrate(np.array([0., 0., .6*np.sin(.12*i)]), np.array([0., 0., 9.81]), .04)
        current = ((rays+arm) @ old.T) @ obs.R - arm
        sample = obs.observe(i*40_000_000, POINTS, current[:, :2])
        if sample:
            out.append(sample)
    assert out
    for sample in out:
        assert sample.depth_m == pytest.approx(1.)
        np.testing.assert_allclose(sample.body_mps, 0., atol=1e-10)


def test_depth_change_uses_common_units_over_a_forward_return_cycle():
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    # Supply the force at the first image, just as the IMU timeline does.
    obs.integrate(np.zeros(3), np.array([0., 0., 9.81]), .01)
    obs.observe(0, POINTS, POINTS)
    initial = depth = .65
    previous_a = 0.
    dt = .04
    v = -.5*dt*.5/np.tan(.16/2)
    depths = {0: initial}
    count = 0
    for i in range(1, 201):
        a = .5*np.sin(.16*i)
        mid = .5*(previous_a+a)
        dz = (v+.5*mid*dt)*dt
        v += mid*dt
        previous_a = a
        ns = i*40_000_000
        depths[ns] = depth-dz
        obs.integrate(np.zeros(3), np.array([0., 0., 9.81+a]), dt)
        # Static points on a plane, observed from two successive depths.
        sample = obs.observe(ns, POINTS*initial/depth, POINTS*initial/depths[ns])
        depth = depths[ns]
        if sample:
            count += 1
            expected = (depths[sample.start_ns]-depth)/((ns-sample.start_ns)*1e-9)
            assert sample.depth_m == pytest.approx(depth)
            np.testing.assert_allclose(sample.body_mps, [0., 0., expected], atol=1e-10)
    assert count >= 4


def test_retired_points_get_one_velocity_only_tracking_pass():
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from unittest.mock import Mock
    from openvio_slam.ros.vio_node import OpenVIOSLAMNode
    image = np.zeros((40, 40), dtype=np.uint8)
    endpoints = POINTS.astype(np.float32)*10+20
    node = Mock(_prev_img=image, _retired_pts=endpoints,
                _camera_model=SimpleNamespace(cx=20., cy=20., fx=10., fy=10.))
    node._velocity_observer.last_ns = 1_000_000_000
    node._velocity_observer.observe.return_value = None
    node._klt.track.return_value = endpoints+1., np.ones(len(endpoints), dtype=bool)
    empty = np.empty((0, 2))
    for i in (1, 2):
        stamp = SimpleNamespace(sec=1, nanosec=i*40_000_000)
        OpenVIOSLAMNode._observe_velocity(node, stamp, image, empty, np.zeros(0, dtype=bool))
        _, previous, current = node._velocity_observer.observe.call_args.args
        if i == 1:
            np.testing.assert_allclose(previous, POINTS, atol=1e-6)
            np.testing.assert_allclose(current, POINTS+.1, atol=1e-6)
        else:
            assert len(previous) == len(current) == 0
    assert node._retired_pts is None
    node._klt.track.assert_called_once()
    node._feature_mgr.process_frame.assert_not_called()


@pytest.mark.parametrize('duration,tracks,missing,accepted', [
    (120, 12, 0, True), (121, 19, 0, False), (200, 30, 0, True),
    (300, 20, 0, True), (301, 30, 0, False), (200, 30, 10, False),
    (80, 30, 10, False),
])
def test_long_frame_requires_full_imu_coverage_and_extra_inliers(duration, tracks, missing, accepted):
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    obs.observe(0, POINTS, POINTS)
    obs.fit.append((0, 1., 1., 1.))
    for _ in range(duration-missing):
        obs.integrate(np.zeros(3), np.zeros(3), .001)
    obs.observe(duration*1_000_000, POINTS[:tracks], POINTS[:tracks])
    assert bool(obs.fit) == accepted
    assert obs.start_ns == (0 if accepted else duration*1_000_000)


def test_two_changes_must_agree_then_conflicting_motion_invalidates_scale():
    from openvio_slam.estimator.visual_velocity import _Block
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    a = np.array([1., 0., 0.])
    zero = np.zeros(3)

    def change(k, force):
        obs.blocks.clear()
        block = _Block(1., a, zero, force, force)
        obs.blocks.extend([_Block(1., zero, zero, zero, zero)]*2+[block])
        return obs._estimate((k-1)*10**9, k*10**9, block)

    assert change(1, 2*a) is None
    assert change(2, 2*a).depth_m == pytest.approx(2.)
    assert change(3, -2*a) is not None
    assert change(4, -2*a) is None
    assert change(5, -2*a) is None
    assert not obs.fit
    tilted = np.array([.85, np.sqrt(1-.85**2), 0.])
    assert change(6, tilted) is None
    assert change(7, tilted) is None
    # Only the magnitude ratio is one. The directional projection is .85.
    assert change(8, tilted).depth_m == pytest.approx(1.)
    assert change(25, zero) is None
    assert not obs.fit


def test_motion_coverage_intersects_independent_moving_time_only():
    from tools.velocity_report import motion_support
    t = np.arange(22)*100_000_000
    position = np.zeros((22, 3))
    position[7:, 0] = .1
    windows = np.array([[0, 2], [4, 9], [10, 20]])*100_000_000
    result = motion_support(t, windows, t, position)
    assert result['reference_motion_s'] == pytest.approx(.7)
    assert result['motion_coverage'] == pytest.approx(5/7)
    assert motion_support(t, windows[:0], t, position)['motion_coverage'] == 0
    assert motion_support(t, windows, t, position*0)['motion_coverage'] is None
    # A missing board observation splits the first interval. A short
    # reference ending at .7 s cannot form another complete window.
    sparse = [0, 1, 2, 3, 5, 6, 7]
    result = motion_support(t, windows, t[sparse], position[sparse])
    assert result['reference_motion_s'] == 0
    assert result['motion_coverage'] is None


def scale_change(obs, second, cosine, magnitude=.6):
    """Construct a three-block change with unit flow along X."""
    from openvio_slam.estimator.visual_velocity import _Block

    zero = np.zeros(3)
    force = magnitude * np.array([cosine, np.sqrt(1 - cosine**2), 0.])
    block = _Block(1., np.array([1., 0., 0.]), zero, force, force)
    obs.blocks.clear()
    obs.blocks.extend([_Block(1., zero, zero, zero, zero)] * 2 + [block])
    return obs._estimate((second - 1) * 10**9, second * 10**9, block)


def test_borderline_change_keeps_scale_without_voting_or_forgiving_conflicts():
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    assert scale_change(obs, 1, 1.) is None
    assert scale_change(obs, 2, 1.).depth_m == pytest.approx(.6)
    accepted = list(obs.fit)
    assert scale_change(obs, 3, -.3) is not None
    assert scale_change(obs, 4, .7498).depth_m == pytest.approx(.6)
    assert list(obs.fit) == accepted and obs.conflicts == 1
    # A second contradiction must still disable output, and a third clears it.
    assert scale_change(obs, 5, -.3) is None
    assert scale_change(obs, 6, -1.) is None
    assert not obs.fit


@pytest.mark.parametrize('cosine,magnitude', [(.7, .2), (.7, 1.2), (.49, .6)])
def test_incompatible_magnitude_or_direction_still_invalidates_scale(cosine, magnitude):
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    for k in (1, 2):
        scale_change(obs, k, 1.)
    assert scale_change(obs, 3, cosine, magnitude) is not None
    assert scale_change(obs, 4, cosine, magnitude) is None
    assert obs.conflicts == 2


def test_ambiguous_changes_cannot_bootstrap_or_extend_a_fit():
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    for k in (1, 2, 3):
        assert scale_change(obs, k, .74) is None
    assert not obs.fit
    for k in (4, 5):
        scale_change(obs, k, 1.)
    for k in range(6, 20):
        assert scale_change(obs, k, .74).depth_m == pytest.approx(.6)
    assert scale_change(obs, 20, .74) is None
    assert scale_change(obs, 21, .74) is None
    assert not obs.fit


def test_untracked_pair_revokes_previous_scale_for_conflict_test():
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3))
    for k in (1, 2):
        scale_change(obs, k, 1.)
    obs.last_ns = obs.start_ns = 2_000_000_000
    obs.elapsed = .06
    obs.observe(2_060_000_000, POINTS[:3], POINTS[:3])
    assert obs.step is None and len(obs.fit) == 2
    scale_change(obs, 3, .74)
    assert obs.conflicts == 1
