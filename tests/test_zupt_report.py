from types import SimpleNamespace

import numpy as np
import pytest

from tools.zupt_report import StopTrace, audit


def test_stop_trace_excludes_initialization_and_split_steps():
    node = SimpleNamespace(_zupt=SimpleNamespace(state="UNKNOWN"), _initialized=False, _last_zupt_applied=False,
                           _integrate_sample=lambda *args: None)
    trace = StopTrace(node)
    def sample(dt, physical):
        node._integrate_sample(np.array([0., .1, 0.]), None, dt, physical)
    sample(.01, .01)
    node._initialized = True
    sample(.004, .01)
    sample(.006, 0.)
    node._last_zupt_applied = True
    sample(.005, .011)
    sample(.003, 0.)
    trace.finish_frame(SimpleNamespace(left=(10**18,)))
    z = trace.arrays()
    assert list(z['zupt_ns']) == [10**18-11_000_000, 10**18]
    assert list(z['zupt_applied']) == [False, True]


def test_target_motion_and_uncovered_endpoints():
    ts = np.arange(21)*50_000_000
    mask = ts % 100_000_000 == 0
    rate = np.zeros(len(ts))
    pts = np.zeros((len(ts), 48, 2))
    r = audit(ts, rate, mask, ts, pts)
    assert r['quiet'] == 17 and r['quiet_updates'] == 9
    pts[:, :, 0] = np.arange(len(ts))[:, None]*2.
    r = audit(ts, rate, mask, ts, pts)
    assert r['moving'] == 17 and r['moving_updates'] == 9
    with pytest.raises(ValueError):
        audit(ts+10**10, rate, mask, ts, pts)
