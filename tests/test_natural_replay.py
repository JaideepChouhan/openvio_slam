"""Offline target exclusion and parallax checks."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.check_parallax import residual
from tools.natural_replay import allowed, background_mask, exclude_target


def cache():
    xy = np.mgrid[:8, :6].T.reshape(-1, 2).astype(float)
    return dict(obj=np.column_stack([xy, np.zeros(len(xy))]), frames=2,
                points=np.array([xy*10+[80, 70], xy*10+[120, 70]]),
                size=(320, 240), d=np.zeros(5),
                k=np.array([[300., 0., 160.], [0., 300., 120.], [0., 0., 1.]]))


def test_exclude_all_views_including_outer_squares_and_margin():
    data = cache()
    mask = background_mask(data)
    assert mask.shape == (240, 320)
    assert not allowed(mask, data['points'].reshape(-1, 2)).any()
    assert not allowed(mask, np.array([[54, 44], [216, 146], [170, 92]])).any()
    assert allowed(mask, np.array([[53, 44], [217, 146]])).all()
    data['frames'] += 1
    with pytest.raises(ValueError, match='every image'):
        background_mask(data)


def test_target_exclusion_blocks_endpoints_and_keeps_existing_exclusions():
    mask = background_mask(cache())
    previous = np.array([[25., 28.], [102., 90.], [40., 70.], [0., 0.]])
    current = np.array([[26., 28.], [5., 8.], [112., 85.], [np.nan, np.nan]])
    node = SimpleNamespace(_orb=Mock(), _klt=Mock())
    old = node._orb.detect_and_describe
    old.return_value = previous, np.arange(4)
    node._klt.track.return_value = current, np.array([True, True, True, False])
    exclude_target(node, mask)
    prior = np.full_like(mask, 255)
    prior[1, 5] = 0
    image = np.full_like(mask, 80)
    _, indexes = node._orb.detect_and_describe(image, prior)
    np.testing.assert_array_equal(indexes, [0, 2, 3])
    assert old.call_args.args[1][1, 5] == 0
    assert old.call_args.args[1][90, 102] == 0
    matched, valid = node._klt.track(image, image, previous)
    np.testing.assert_array_equal(valid, [True, False, False, False])
    assert np.isnan(matched[~valid]).all()
    assert np.all(image == 80)


def test_derotated_horizontal_motion_is_inversely_proportional_to_depth():
    k = cache()['k']
    points = np.array([[0., .1, 1.], [.1, .1, 2.]])
    rot = Rotation.from_rotvec([.04, .07, -.02]).as_matrix()

    def project(x):
        rays = x @ k.T
        return rays[:, :2]/rays[:, 2, None]

    before = project(points)
    after = project((points-[.04, 0., 0.]) @ rot)
    np.testing.assert_allclose(residual(before, after, k, rot), [[-12, 0], [-6, 0]],
                               atol=1e-10)


def test_paired_scoring_requires_both_timestamps():
    from tools.velocity_report import paired_windows

    def trace(windows):
        return dict(states=None, image_ns=None, velocity_ns=np.array(windows, dtype=np.int64),
                    visual_mps=np.ones((2, 3)), depth_m=np.array([1., 2.]))

    a, b = paired_windows(trace([[1, 2], [3, 4]]), trace([[0, 2], [3, 4]]))
    for item in (a, b):
        np.testing.assert_array_equal(item['velocity_ns'], [[3, 4]])
        np.testing.assert_array_equal(item['depth_m'], [2.])
