import numpy as np
import pytest

from tools.check_rig_measurements import check_axes


def test_signed_measurements_in_mm_and_unknown_fore_aft():
    a = np.random.default_rng(13).normal(size=(300, 9))
    truth = np.array([-.035, .05, .1, .06, -.22, .17, 0., 0., -9.81])
    y = a @ truth
    result = check_axes(a, y, 50, 100)
    np.testing.assert_allclose(result['free_mm'], [-35, 50, 100], atol=1e-7)
    np.testing.assert_allclose(result['deviation_yz_mm'], 0, atol=1e-7)
    assert result['constrained_x_mm'] == pytest.approx(-35)
    assert result['constrained_gravity_m_s2'] == pytest.approx(9.81)
    assert result['constrained_median_m_s'] < 1e-9
    assert 'measured_median_m_s' not in result
    measured = check_axes(a, y, 50, 100, -35)
    assert measured['distance_to_measured_mm'] < 1e-7
    assert measured['measured_median_m_s'] < 1e-9
    assert check_axes(a, y, 50, 100, 35)['distance_to_measured_mm'] == pytest.approx(70)
    wrong = check_axes(a, y, -50, 100)
    assert wrong['constrained_median_m_s'] > .01
    np.testing.assert_allclose(wrong['deviation_yz_mm'], [100, 0], atol=1e-7)


def test_reject_confounded_translation_and_invalid_measurement():
    a = np.random.default_rng(17).normal(size=(300, 9))
    a[:, 0] = a[:, 3]
    with pytest.raises(ValueError, match='underconstrained'):
        check_axes(a, np.zeros(300), 0, 0)
    with pytest.raises(ValueError, match='finite'):
        check_axes(a, np.zeros(300), np.nan, 0)
