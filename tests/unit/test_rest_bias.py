"""Regressions for independent gyro-bias renewal on prolonged stops."""
from types import SimpleNamespace

import numpy as np
import pytest

from openvio_slam.constraints.rest_bias import RestBias
from openvio_slam.constraints.zupt import ZUPTDetector
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.utils.so3 import log_map


def estimator():
    f = MSCKF(dict(static_gyro_noise=.00015, gyro_bias_walk=.00002,
                    force_at_endpoint=True), SimpleNamespace(fx=517., fy=518.),
              dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
    f.state.P[9:12, 9:12] = np.eye(3) * 1e-8
    return f


class Scene:
    def __init__(self):
        self.rest = RestBias(3.)
        self.f = estimator()
        self.valid = np.ones(20, bool)
        self.points = np.zeros((20, 2))
        self.shift = 0.
        self.image = np.zeros((20, 20), np.uint8)
        self.time = 0
        self.frame()

    def track(self, previous, current, points):
        assert previous is self.image
        return points + [self.shift, 0.], self.valid

    def frame(self, flow=.01):
        return self.rest.frame(self.time, self.image, self.points, self.valid,
                               flow, self, self.f, True)

    def advance(self, seconds, rate=.0012):
        renewed = []
        for i in range(round(seconds * 100)):
            self.time += 10_000_000
            self.rest.sample(np.array([0., 0., rate]), .01, .01, self.f.state.b_g)
            if i % 5 == 4 and self.frame():
                renewed.append(self.time)
        return renewed


def test_shift_requires_independent_window_and_fresh_mean():
    s = Scene()
    assert not s.advance(3)
    assert s.rest.holding and s.rest.pending
    np.testing.assert_array_equal(s.f.state.b_g, np.zeros(3))
    assert s.advance(3, .0015) == [6_000_000_000]
    np.testing.assert_allclose(s.f.state.b_g, [0., 0., .0015])
    assert s.rest.renewals == 1
    np.testing.assert_allclose(s.f.state.P[9:12, 9:12],
                               np.eye(3) * (.00015**2 / 3 + .00002**2))


def test_slow_turn_with_small_frame_flow_fails_long_anchor():
    s = Scene()
    s.shift = 1.5
    assert not s.advance(6)
    assert not s.rest.holding and not s.rest.renewals


def test_unchanged_bias_preserves_normal_propagation():
    s = Scene()
    assert not s.advance(9, .00004)
    assert not s.rest.holding
    assert ZUPTDetector({}).rest_bias is None


def test_brief_shift_is_not_a_new_prior():
    s = Scene()
    s.advance(3)
    assert not s.advance(3, 0.)
    assert not s.rest.holding and not s.rest.renewals


def test_no_double_count_from_split_intervals():
    s = Scene()
    s.advance(3)
    for dt, physical in [(.004, 0.), (.006, .01)]:
        assert s.rest.sample(np.zeros(3), dt, physical, np.zeros(3))
    assert s.rest.duration == 0.
    assert not s.rest.sample(np.array([0., 0., .01]), .01, .01, np.zeros(3))
    assert not s.rest.holding


@pytest.mark.parametrize('failure', ['flow', 'lost', 'slow', 'invalid', 'few'])
def test_release_before_calibration(failure):
    s = Scene()
    s.advance(3)
    s.time += 500_000_000
    if failure == 'slow':
        s.shift = .5
    if failure == 'few':
        s.valid[:10] = False
    s.frame(dict(flow=.5, lost=None, invalid=np.nan).get(failure, .01))
    assert not s.rest.holding and not s.rest.renewals


def test_bias_reset_preserves_full_marginal_and_clone_psd():
    f = estimator()
    f.propagate(np.ones(3), np.array([0., 0., 9.81]), .01)
    f.augment_state(3)
    p = f.state.P.copy()
    keep = np.r_[0:9, 12:len(p)]
    assert np.any(p[:3, 9:12])
    f.renew_gyro_bias(np.zeros(3), 1e-8)
    np.testing.assert_array_equal(f.state.P[keep][:, keep], p[keep][:, keep])
    assert not np.any(f.state.P[keep, 9:12])
    assert not np.any(f.state.P[9:12, keep])
    assert np.linalg.eigvalsh(f.state.P)[0] >= -1e-12


def test_zero_rate_uses_consistent_transition_and_releases():
    f = estimator()
    g = np.array([0., 0., .03])
    a = np.array([0., 0., 9.81])
    p = f.state.P[:3, :3].copy()
    f.propagate(g, a, .01, stopped=True)
    np.testing.assert_array_equal(f.state.R_GI, np.eye(3))
    assert not np.any(f.state.P[:9, 9:12])
    np.testing.assert_allclose(f.state.P[:3, :3] - p, np.eye(3) * .00015**2 * .01)
    f.propagate(g, a, .01)
    np.testing.assert_allclose(log_map(f.state.R_GI), g * .01)
    assert np.any(f.state.P[:3, 9:12])


@pytest.mark.parametrize('duration', [0, -1., True, 12., float('nan')])
def test_reject_invalid_windows(duration):
    with pytest.raises(ValueError, match='rest_bias_s'):
        RestBias(duration)


def test_confirmed_stop_without_bias_shift_releases_on_real_rotation():
    s = Scene()
    s.rest.confirm_stops = True
    s.advance(.5, 0.)
    assert s.rest.fixed_view and not s.rest.holding
    s.advance(2.5, 0.)
    assert s.rest.fixed_view and not s.rest.holding and not s.rest.pending and not s.rest.renewals
    assert not s.rest.sample(np.array([0., 0., .03]), .01, .01, s.f.state.b_g)
    assert not s.rest.holding and not s.rest.fixed_view


def test_stop_evidence_expires_on_subpixel_creep_and_missing_frames():
    s = Scene()
    s.rest.confirm_stops = True
    s.advance(3, 0.)
    s.shift = .5
    s.advance(.5, .001)
    assert not s.rest.holding and not s.rest.fixed_view
    s.shift = 0.
    s.advance(3.5, 0.)
    assert s.rest.fixed_view and not s.rest.holding
    s.time += 200_000_000
    s.frame()
    assert not s.rest.holding and not s.rest.fixed_view


@pytest.mark.parametrize('config', [{'confirm_stops': True}, {'confirm_stops': 'true', 'rest_bias_s': 3}])
def test_require_explicit_stop_window_and_boolean(config):
    with pytest.raises(ValueError, match='confirm_stops'):
        ZUPTDetector(config)
