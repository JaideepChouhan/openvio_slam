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
    assert score(trace, times+1, wc, board, ic, arm)['matched'] == 0
