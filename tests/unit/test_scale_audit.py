import csv
from io import StringIO
from types import SimpleNamespace

import numpy as np
import pytest

from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.estimator.visual_velocity import Sample, VisualVelocity, _Block
from tools.benchmarking.scale_audit import audit, evidence


def test_evidence_handles_zero_excitation_and_unequal_blocks():
    z = np.zeros(3)
    a = _Block(.25, z, z, z, z)
    b = _Block(.25, np.array([1., 0., 0.]), z, z, z)
    c = _Block(.75, z, z, z, np.array([-2., 0., 0.]))
    assert evidence([a, b]) == {}
    assert evidence([a, a, a])['cosine'] is None
    row = evidence([a, b, c])
    assert row['flow_norm'] == 3. and row['imu_norm'] == 2. and row['cosine'] == 1.
    assert row['flow_x_per_s'] == -3. and row['imu_x_mps'] == -2.
    assert row['k_s2'] == pytest.approx(1.25/6)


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
            sample = Sample(0, 200_000_000, np.zeros(3), .6, .99, .7, np.array([.01, 0., 0.]))
            m.update(200_000_000, f.state, sample)

    stream = StringIO()
    original = MSCKF.propagate
    audit(stream, replay)
    assert MSCKF.propagate is original
    rows = list(csv.DictReader(StringIO(stream.getvalue())))
    assert [r['segment'] for r in rows] == ['1', '1', '2', '2']
    for r in rows[::2]:
        assert float(r['time_s']) == 0
        assert r['continuing'] == '0'
        assert r['ramp_x_mps3'] == r['depth_m'] == ''
        assert float(r['camera_R0']) == 1. and float(r['up_z_mps2']) == 9.81
        assert float(r['pending_m']) == pytest.approx(
            abs(float(r['raw_x_m']) - float(r['output_x_m'])))
        assert float(r['propagation_x_m']) == pytest.approx(.005)
        assert float(r['raw_x_m']) == pytest.approx(.005 + float(r['zupt_x_m']))
    for r in rows[1::2]:
        assert float(r['ramp_x_mps3']) == .01
        assert float(r['raw_depth_m']) == .7 and float(r['depth_m']) == .6
        assert float(r['time_s']) == pytest.approx(.1)
        assert float(r['propagation_x_m']) == float(r['zupt_x_m']) == 0.


def test_tilt_drift_predicts_lateral_error_with_exact_clock_match():
    from scipy.spatial.transform import Rotation
    from tools.benchmarking.scale_residual import compare

    stamps = 1_700_000_000_000_000_000 + np.arange(4)*1_000_000_000
    rows = []
    for i, ns in enumerate(stamps):
        row = dict(segment='1', ns=str(ns - 43), time_s=str(i), k_s2='.5', relative_depth='1.2')
        rot = Rotation.from_rotvec([0., .004*i, 0.]).as_matrix()
        row.update({f'camera_R{j}': v for j, v in enumerate(rot.flat)})
        for axis in 'xyz':
            row[f'up_{axis}_mps2'] = 9.81 if axis == 'z' else 0.
            row[f'flow_{axis}_per_s'] = .1 if axis == 'x' else 0.
            row[f'imu_{axis}_mps'] = .05 + .5*.004*9.81 if axis == 'x' else 0.
        rows.append(row)
    args = rows, stamps, Rotation.identity(4), np.tile([0., 0., .6], (4, 1))
    with pytest.raises(ValueError, match='matching poses'):
        compare(*args, -42, (0., 3.))
    result = compare(*args, -43, (0., 3.))
    assert result['changes'] == 4
    assert result['predicted_camera_mmps3'][0] == pytest.approx(39.24)
    assert result['raw_rms_mmps'] == pytest.approx(19.62)
    assert result['predicted_rms_mmps'] < 1e-9
