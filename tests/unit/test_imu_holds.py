from pathlib import Path

import numpy as np
import pytest

from tools.fit_imu_holds import compare, read_holds


def test_recorded_validation_stays_out_of_fit():
    train, test = read_holds(Path(__file__).resolve().parents[1] / 'data/imu_holds_20261226.csv')
    result = compare(train, test)
    assert not result['both_signs_each_axis']
    assert result['sphere']['test_rms'] < .01 < result['unchanged']['test_rms']
    assert result['diagonal']['condition'] > 500
    assert result['sphere']['gain'] == compare(train, test * 1.03)['sphere']['gain']


def test_bias_and_gain_from_oblique_holds():
    rng = np.random.default_rng(212)
    directions = rng.normal(size=(30, 3))
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    bias = np.array([.3, -.2, .5])
    gains = np.array([.96, 1.02, 1.07])
    measurements = directions * 9.81 / gains + bias
    result = compare(measurements[:20], measurements[20:])
    assert result['both_signs_each_axis']
    np.testing.assert_allclose(result['diagonal']['offset_mps2'], bias, atol=1e-8)
    np.testing.assert_allclose(result['diagonal']['gain'], gains, atol=1e-8)
    with pytest.raises(ValueError):
        compare(np.ones((7, 3)), measurements)
