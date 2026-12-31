import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.benchmarking.route_holds import score


def example():
    t = np.arange(0, 10_000_000_000, 50_000_000)
    states = np.zeros((len(t), 10))
    states[:, 6:10] = Rotation.from_euler('z', 90, degrees=True).as_quat()[[3, 0, 1, 2]]
    states[:, 1] = np.where((t >= 3e9) & (t < 6e9), .10, 0.)
    marks = [('A0', 0), ('B1', 3_000_000_000), ('A1', 6_000_000_000)]
    return t, states, marks


def test_rotated_route_retains_height_and_scale_errors():
    t, states, marks = example()
    states[t >= 6e9, 2] = .06
    result = score(t, states, marks, 10., [-.016, .05, .1])
    assert result['stops'][0]['error_cm'] == pytest.approx(0.)
    assert result['final_cm'] == pytest.approx(6.)
    assert result['stop_rmse_cm'] == pytest.approx(np.sqrt(18))
    assert score(t, states, marks, 20., [0., 0., 0.])['stops'][0]['error_cm'] == pytest.approx(10.)


def test_missing_hold_or_internal_dropout_fails_closed():
    t, states, marks = example()
    with pytest.raises(ValueError, match='complete'):
        score(t, states, marks[:-1], 10., [0., 0., 0.])
    keep = (t < 4e9) | (t > 4.4e9)
    with pytest.raises(ValueError, match='B1'):
        score(t[keep], states[keep], marks, 10., [0., 0., 0.])


def test_lever_arm_rotation_does_not_look_like_camera_translation():
    t, states, marks = example()
    arm = np.array([.0, .05, .10])
    twist = t >= 6e9
    orientation = Rotation.from_euler('z', 100, degrees=True)
    states[twist, 6:10] = orientation.as_quat()[[3, 0, 1, 2]]
    states[twist, :3] = Rotation.from_euler('z', 90, degrees=True).apply(arm) - orientation.apply(arm)
    result = score(t, states, marks, 10., arm)
    assert result['final_cm'] == pytest.approx(0.)
    assert result['stops'][-1]['rotation_deg'] == pytest.approx(10.)


def test_pending_limit_audit_verifies_original_before_removing_cap():
    from tools.benchmarking.route_holds import fallback_tail

    t = np.arange(0, 5_000_000_000, 100_000_000)
    raw = np.zeros((len(t), 10))
    raw[1:, 0] = .3
    output = raw.copy()
    output[:, 0] = np.minimum(np.arange(len(t))*.005, .105)
    active = t == 0
    alternate, events = fallback_tail(t, output, raw, active)
    assert events[0]['world_cm'][0] == pytest.approx(-19.5)
    assert alternate[-1, 0] == pytest.approx(.245)
    output[-1, 0] += .01
    with pytest.raises(ValueError, match='reconstruction'):
        fallback_tail(t, output, raw, active)
