from pathlib import Path

import numpy as np
import pytest

from tools.check_gravity import models, score
from tools.fit_imu_holds import read_holds
from test_calibrate_rig import trajectory


def test_firmware_gain_is_fixed_and_test_holds_do_not_affect_fit():
    train, test = read_holds(Path(__file__).resolve().parents[1] / 'data/imu_holds_20261226.csv')
    b, scale = models(train, test, .9405, 9.81)['fixed_gain_bias']
    assert scale == 1/.9405
    np.testing.assert_allclose(b, models(train, test*1.1, .9405, 9.81)['fixed_gain_bias'][0])
    assert np.sqrt(np.mean((np.linalg.norm((test-b)*scale, axis=1)-9.81)**2)) < .02
    with pytest.raises(ValueError):
        models(train, test, 0., 9.81)


def test_known_motion_exposes_scale_even_when_bias_is_free():
    data, _, arm, shift = trajectory()
    before = data['imu'].copy()
    profiles = {'true': (np.array([.07, -.04, .12]), 1.),
                'scaled': (np.zeros(3), .94), 'bias': (np.zeros(3), 1.)}
    result = score(data, profiles, arm, 9.81)
    assert abs(result['offset_ms']-1000*shift) < 2
    rows = result['models']
    assert rows['true']['rms_delta_v_mps'] < .002
    assert rows['bias']['rms_delta_v_mps'] > rows['true']['rms_delta_v_mps']
    assert abs(rows['true']['fitted_gravity_mps2']-9.81) < .01
    assert abs(rows['bias']['fitted_gravity_mps2']-9.81) < .01
    assert rows['scaled']['fitted_gravity_mps2'] < 9.4
    np.testing.assert_array_equal(data['imu'], before)


@pytest.mark.parametrize('profile', [
    {}, {'gain': 1, 'offset_mps2': [0, 1]},
    {'gain': True, 'offset_mps2': [0, 0, 0]},
    {'gain': -1, 'offset_mps2': [0, 0, 0]},
    {'gain': np.nan, 'offset_mps2': [0, 0, 0]},
    {'gain': 1, 'offset_mps2': [0, np.inf, 0]},
])
def test_reject_invalid_calibration(profile):
    from openvio_slam.imu.accel import AccelCalibration
    with pytest.raises(ValueError):
        AccelCalibration(profile)


def test_rotation_about_fixed_sensor_does_not_translate():
    from test_visual_consistency import make_filter
    from openvio_slam.utils.so3 import exp_map
    f = make_filter(force_at_endpoint=True)
    old = make_filter(force_at_endpoint=False)
    rate = np.array([0., 1., 0.])
    for i in range(1, 101):
        # Pure rotation about the IMU. Body force measured at the right endpoint.
        a = exp_map(rate * (.01*i)).T @ -f.gravity
        for model in (old, f):
            model.propagate(rate, a, .01)
    assert np.linalg.norm(old.state.p_GI) > .049
    np.testing.assert_allclose(f.state.v_GI, 0., atol=1e-12)
    np.testing.assert_allclose(f.state.p_GI, 0., atol=1e-12)
    assert np.linalg.eigvalsh(f.state.P).min() > 0


def test_calibration_applied_once_before_interpolation_and_shared_gravity(tmp_path, monkeypatch):
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from unittest.mock import Mock
    from openvio_slam.imu.timeline import ImuTimeline
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / 'openvio_slam/ros'))
    from vio_node import OpenVIOSLAMNode

    path = tmp_path / 'slam.yaml'
    path.write_text('imu:\n  gravity: 9.79\n  force_at_endpoint: true\n'
                    '  accel_calibration: {offset_mps2: [1, 2, 3], gain: 1.1}\n')
    node = Mock(_camera_ready=True, _last_imu_t=None, _imu_dt_window=[],
                _timeline=ImuTimeline(), _n_imu=0)
    node.get_parameter.return_value.value = str(path)
    cfg = OpenVIOSLAMNode._load_config(node)
    assert cfg['estimator']['force_at_endpoint']
    assert all(cfg[k]['gravity'] == 9.79 for k in ('estimator', 'init', 'constraints'))
    for ns in (10, 20):
        msg = SimpleNamespace(angular_velocity=SimpleNamespace(x=1., y=2., z=3.),
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=ns)),
                              linear_acceleration=SimpleNamespace(x=1., y=2., z=ns))
        OpenVIOSLAMNode._imu_callback(node, msg)
        assert msg.linear_acceleration.z == ns
    gyro, accel, _, _ = node._timeline.take(15, 0)[1][0]
    np.testing.assert_allclose(gyro, [1., 2., 3.])
    np.testing.assert_allclose(accel, [0., 0., 13.2])
