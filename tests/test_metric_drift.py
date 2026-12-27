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
