import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.metric_drift import errors


def test_metric_drift_uses_shared_stamps_and_keeps_scale_and_height_errors():
    n = 70
    t = 10**18 + np.arange(n)*40_000_000
    gw = Rotation.from_euler('xyz', [.2, .3, .7])
    gi = Rotation.from_rotvec(np.linspace([0., 0., 0.], [.5, .3, -.2], n))
    ic = Rotation.from_euler('xyz', [.9, -.1, .7])
    arm = np.array([-.016, .05, .1])
    wc = gw.inv()*gi*ic
    p = np.zeros((n, 3))
    p[20:, 0] = .50
    pc = gw.inv().apply(p+gi.apply(arm)) + np.array([.1, .2, -.6])
    board = -wc.inv().apply(pc)
    x = np.zeros((n, 16))
    x[:, [7, 8, 9, 6]] = gi.as_quat()
    x[:, :3] = p
    bad = x.copy()
    bad[:, 0] *= 1.6
    bad[20:, 2] += .4
    x[-1, 0] = 100.  # This stamp is missing from the other trace.
    metrics = errors(t, wc, board, {'good': (t, x), 'bad': (t[:-1], bad[:-1])}, ic, arm)
    assert metrics['common'] == n-1
    good, bad = metrics['traces'].values()
    assert max(good.values()) < 1.e-10
    assert bad['end_m'] == pytest.approx(.5)
    assert bad['rms_m'] == pytest.approx(.5*np.sqrt(49/69))
    assert bad['horizontal_rms_m']/bad['vertical_rms_m'] == pytest.approx(.75)


def test_reject_invalid_match():
    t = np.arange(60)*40_000_000
    x = np.zeros((60, 16))
    for ts in (t[::-1], t+1):
        with pytest.raises(ValueError):
            errors(t, None, None, {'invalid': (ts, x)}, None, None)


def test_motion_score_separates_pose_gain_twist_and_rotating_arm():
    n = 61
    t = 10**18 + np.arange(n)*50_000_000
    gi = Rotation.from_euler('z', np.arange(n)*.04)
    ic = Rotation.from_euler('x', .6)
    arm = np.array([.1, 0., .05])
    wc = gi*ic
    p = np.zeros((n, 3))
    p[:, 0] = np.arange(n)*.005
    board = -wc.inv().apply(p+gi.apply(arm))
    x = np.zeros((n, 16))
    x[:, [7, 8, 9, 6]] = gi.as_quat()
    x[:, :3] = p*.5
    x[1:, 3] = .1
    score = errors(t, wc, board, {'test': (t, x)}, ic, arm, motion=True)
    m = score['traces']['test']['motion']
    assert m['moving_windows'] == 4
    assert m['pose']['gain'] == pytest.approx(.5)
    assert m['pose']['rmse_mps'] == pytest.approx(.05)
    assert m['twist']['gain'] == pytest.approx(1.)
    assert m['twist']['rmse_mps'] < 1.e-12


def test_registered_heading_and_undo_use_gravity_axis_and_exact_stamps():
    from tools.metric_drift import frame_traces

    t = np.arange(71)*50_000_000
    angle = np.zeros(len(t))
    angle[10:] = .03
    tilted = Rotation.from_euler('x', .8)
    ic = Rotation.from_euler('y', .3)
    gi = Rotation.from_euler('z', angle) * tilted
    q = gi.as_quat()[:, [3, 0, 1, 2]]
    x = np.zeros((len(t), 10))
    x[:, 6:10] = q
    run = dict(image_ns=t, states=x, filter_states=x)
    local = dict(image_ns=t[1:], heading_rad=angle[1:],
                 quaternion=q[1:], position=np.zeros((len(t)-1, 3)))
    traces = frame_traces(run, local)
    wc = Rotation.from_matrix(np.tile((tilted * ic).as_matrix(), (len(t), 1, 1)))
    result = errors(t, wc, np.zeros((len(t), 3)), traces, ic, np.zeros(3), heading=True)
    scores = result['traces']
    assert scores['registered']['heading_rms_deg'] == pytest.approx(
        np.degrees(np.mean(angle**2)**.5))
    assert scores['unaligned_attitude_only']['heading_rms_deg'] < 1e-10
    np.testing.assert_array_equal(x[:, 6:10], q)
    local['image_ns'] = t[:-1]
    with pytest.raises(ValueError, match='timestamps'):
        frame_traces(run, local)
