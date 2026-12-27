import numpy as np
import pytest

from openvio_slam.constraints.zupt import ZUPTDetector


def step(d, rate=0., force=9.81, flow=.01, dt=.01):
    d.add_measurement((rate, 0., 0.), (0., 0., force))
    return d.allow_update(dt, flow)


def at_rest():
    d = ZUPTDetector({})
    for _ in range(50):
        step(d)
    assert d.is_stationary()
    return d


def test_turn_after_rest_does_not_relock_on_low_variance():
    d = at_rest()
    for _ in range(100):
        assert not step(d, rate=.12)
        assert d.state == 'MOVING'
    # Zero variance of angular speed is compatible with motion.
    assert d.consistent_window()
    for _ in range(60):
        step(d)
    assert d.is_stationary()


def test_stationary_and_permitted_are_distinct():
    d = ZUPTDetector({})
    for _ in range(19):
        assert not step(d)
    assert step(d) and d.state == 'UNCERTAIN'
    for _ in range(19):
        step(d)
    assert d.is_stationary()
    assert not step(d, force=10.1)
    for _ in range(6):
        assert not step(d)
    assert not d.is_stationary()


@pytest.mark.parametrize('dt', [.005, .01, .02])
def test_flow_conflict_in_seconds(dt):
    d = at_rest()
    assert step(d, flow=.7, dt=dt)
    assert not d.is_stationary()
    for _ in range(int(.21/dt)):
        step(d, flow=.7, dt=dt)
    assert not step(d, flow=.7, dt=dt)
    assert d.state == 'MOVING'


@pytest.mark.parametrize('flow', [None, -1., np.nan, np.inf])
def test_missing_or_invalid_flow_disarms(flow):
    d = at_rest()
    assert not step(d, flow=flow)
    assert d.state == 'UNKNOWN'
    assert step(d)
    assert not d.is_stationary()
    assert not step(d, rate=.6)
    assert not step(d, force=np.nan)
    assert not step(d)


def test_running_moments_match_a_fresh_window():
    rng = np.random.default_rng(100)
    d = ZUPTDetector(dict(zupt_gyro_var_threshold=.001))
    rates = rng.normal(.04, .04, 1000)
    forces = rng.normal(10.1, .07, len(rates))
    for i, (rate, force) in enumerate(zip(rates, forces)):
        step(d, rate, force)
        if i >= 19:
            expected = (np.var(abs(rates[i-19:i+1])) < .001
                        and abs(np.mean(forces[i-19:i+1])-9.81) < .3)
            assert d.consistent_window() == expected


@pytest.mark.parametrize('cfg', [
    {'zupt_quiet_rate': .6}, {'zupt_dwell_s': 0.}, {'zupt_release_s': True},
    {'zupt_quiet_force': np.inf}, {'zupt_noise': -1.}])
def test_invalid_configuration(cfg):
    with pytest.raises(ValueError):
        ZUPTDetector(cfg)


def test_nearly_constant_turn_with_rate_noise_and_a_flow_gap():
    d = at_rest()
    for i in range(50):
        assert not step(d, rate=.12 + (-1)**i * .001)
    assert not step(d, rate=.12, flow=None)
    # After losing the flow history the turn must still be detected
    # within the shorter release window, before the conflict dwell.
    for i in range(10):
        step(d, rate=.12 + (-1)**i * .001)
    assert d.state == 'MOVING'
    assert not step(d, rate=.12)


def test_visual_veto_and_constant_speed_proxy():
    d = at_rest()
    assert not step(d, flow=1.)
    assert not step(d, flow=3.)
    assert d.state == 'MOVING'
    assert not step(d, dt=.1)
    assert d.state == 'UNKNOWN'
