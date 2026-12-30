import csv
from io import StringIO
from types import SimpleNamespace

import numpy as np
import pytest

from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.estimator.visual_velocity import VisualVelocity, _Block
from tools.benchmarking.scale_audit import audit, evidence


def test_evidence_handles_zero_excitation_and_unequal_blocks():
    z = np.zeros(3)
    a = _Block(.25, z, z, z, z)
    b = _Block(.25, np.array([1., 0., 0.]), z, z, z)
    c = _Block(.75, z, z, z, np.array([-2., 0., 0.]))
    assert evidence([a, b]) == {}
    assert evidence([a, a, a])['cosine'] is None
    assert evidence([a, b, c]) == dict(flow_norm=3., imu_norm=2., cosine=1.)


def test_audit_separates_filter_motion_and_resets_between_segments():
    def replay():
        for _ in range(2):
            f = MSCKF({}, SimpleNamespace(fx=500, fy=500),
                      dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
            o = VisualVelocity(f.R_IC, f.p_IC, np.zeros(3))
            m = MetricMotion(f.state, o, SimpleNamespace(max_depth_m=1.5), 0)
            f.propagate(np.zeros(3), np.array([1., 0., 9.81]), .1)
            f.update_zero_velocity(.05)
            m.update(100_000_000, f.state, None)
            m.update(200_000_000, f.state, None)

    stream = StringIO()
    original = MSCKF.propagate
    audit(stream, replay)
    assert MSCKF.propagate is original
    rows = list(csv.DictReader(StringIO(stream.getvalue())))
    assert [r['segment'] for r in rows] == ['1', '1', '2', '2']
    for r in rows[::2]:
        assert float(r['time_s']) == 0
        assert r['continuing'] == '0'
        assert float(r['pending_m']) == pytest.approx(
            abs(float(r['raw_x_m']) - float(r['output_x_m'])))
        assert float(r['propagation_x_m']) == pytest.approx(.005)
        assert float(r['raw_x_m']) == pytest.approx(.005 + float(r['zupt_x_m']))
    for r in rows[1::2]:
        assert float(r['time_s']) == pytest.approx(.1)
        assert float(r['propagation_x_m']) == float(r['zupt_x_m']) == 0.
