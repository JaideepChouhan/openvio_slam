from pathlib import Path

import numpy as np
import pytest

from tools.check_gravity import models, score
from tools.fit_imu_holds import read_holds
from test_calibrate_rig import trajectory


def test_firmware_gain_is_fixed_and_test_holds_do_not_affect_fit():
    train, test = read_holds(Path(__file__).parent / 'data/imu_holds_20261226.csv')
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
