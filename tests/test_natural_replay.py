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


def test_rate_comparison_keeps_imu_and_uses_image_stamps():
    from tools.natural_replay import thin_images
    events = [(0, '/image', (SimpleNamespace(sec=2, nanosec=i*25_000_000), None))
              for i in range(8)]
    events.insert(2, (0, '/imu', None))
    assert list(thin_images(events, 10.)) == [events[0], events[2], events[5]]
    with pytest.raises(ValueError):
        list(thin_images(events, 0))


def test_room_support_with_shift_and_no_output():
    from tools.natural_replay import activity_summary
    events = []
    for i in range(300):
        stamp = SimpleNamespace(sec=2+i//100, nanosec=(i%100)*10_000_000)
        m = SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                            angular_velocity=SimpleNamespace(x=float(i >= 250), y=0., z=0.),
                            linear_acceleration=SimpleNamespace(x=0., y=0., z=9.81))
        events.append((0, '/imu', m))
    data = dict(image_ns=np.array([4_050_000_000, 5_050_000_000]),
                velocity_ns=np.empty((0, 2), np.int64))
    result = activity_summary(events, data, -50_000_000, [])
    assert result['active_s'] == .5 and result['first_active_s'] == .5
    assert result['active_covered_s'] == 0 and result['first_output_s'] is None
    data['velocity_ns'] = np.array([[4_250_000_000, 4_850_000_000]])
    result = activity_summary(events, data, -50_000_000,
                              [(4_700_000_000, .025, False, 0)])
    assert result['active_covered_s'] == pytest.approx(.3)
    assert result['below_visual_gate'] == 1
