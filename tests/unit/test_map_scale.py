"""Causal revisions, ring ownership and the independent pose substitution."""
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.frontend.limits import MapLimits
from openvio_slam.map.scale_refinement import ScaleRefinement
from tools.benchmarking.indoor_report import compare_poses


LIMITS = MapLimits(.35, 1.5, 2., 3., 4)


def motion(scale, *times):
    return NS(active=True, continuing=False, scale=scale, ns=times[-1],
              observer=NS(fit=[(t, 1., 1., 1.) for t in times]))


def test_revisions_are_absolute_about_camera_pivot_and_respect_all_views():
    ref = ScaleRefinement(3, LIMITS)
    center = np.array([.5, .25, -.5])
    points = np.array([[.6, .25, .1], [.5, .25, .8], [.5, .25, -.1]], np.float32)
    original = points.copy()
    ref.record(0, [(.55, .61), (1.25, 1.4), (.36, .45)], center, motion(.5, 1, 2), 7)
    revisions = {}
    ref.update(points, motion(.6, 1, 2, 3), NS(coherence=.95),
               lambda indices, ratios: revisions.update(zip(indices, ratios)))
    assert revisions == {7: 1.2, 9: 1.2}
    np.testing.assert_allclose(points[0], center+1.2*(original[0]-center), atol=1e-7)
    np.testing.assert_array_equal(points[1], original[1])
    ref.update(points, motion(.45, 2, 3, 4), NS(coherence=.95))
    np.testing.assert_allclose(points[:2], center+.9*(original[:2]-center), atol=1e-7)
    np.testing.assert_allclose(points[2], center+1.2*(original[2]-center), atol=1e-7)


@pytest.mark.parametrize('failure', ['expired', 'drop', 'continued', 'missing', 'weak', 'fewer', 'old', 'reset'])
def test_no_revision_on_unsupported_fit(failure):
    ref = ScaleRefinement(1, LIMITS)
    points = np.ones((1, 3))
    ref.record(0, [(.5, .6)], np.zeros(3), motion(.5, 1, 2, 3))
    m = motion(.6, 2, 3, 4)
    if failure == 'expired':
        m = motion(.6, 4, 5, 6)
    if failure == 'drop':
        m.active = False
    if failure == 'continued':
        m.continuing = True
    if failure == 'fewer':
        m = motion(.6, 3, 4)
    if failure == 'old':
        m.ns += 1
    if failure == 'reset':
        ref.clear()
    ref.update(points, m, None if failure == 'missing' else NS(coherence=.89 if failure == 'weak' else .95))
    np.testing.assert_array_equal(points, 1.)
    if failure in ('expired', 'drop', 'reset'):
        assert not ref.pending


def test_ring_overwrite_clears_ownership_for_fixed_view_and_recovery():
    points = np.ones((4, 3))
    ref = ScaleRefinement(4, LIMITS)
    start = motion(.5, 1, 2)
    ref.record(0, [(.6, .7)]*4, np.zeros(3), start, 0)
    ref.record(3, [(.6, .7)]*2, None, start, 4)
    start.active = False
    ref.record(1, [(.6, .7)], np.zeros(3), start, 6)
    ref.update(points, motion(.6, 1, 2, 3), NS(coherence=.95))
    np.testing.assert_allclose(points[:, 0], [1., 1., 1.2, 1.])


def test_checkerboard_pose_substitution_preserves_rays_and_requires_all_stamps():
    t = np.array([10, 20, 30, 40])
    wc = Rotation.from_euler('y', [.02, .05, -.03, -.05])
    centers = np.column_stack(([0., .02, .04, .06], np.zeros(4), np.full(4, -.6)))
    board = -wc.inv().apply(centers)
    p = wc.inv().apply([.03, .01, 0.]-centers)
    rays = p[:, :2]/p[:, 2:]
    trace = dict(map_image_ns=t[:1], map_ray_ns=t, map_rays=rays,
                 map_initial_depth=[1.2*p[0, 2]], map_uv_depth_views=np.array([
                     [0., 0., .95*p[0, 2], 4]]))
    result = compare_poses(trace, t, wc, board, [.08, .06])
    assert result['tracks'] == 1
    assert result['initial_abs_pct_p50_p90'][0] == pytest.approx(20.)
    assert result['revised_abs_pct_p50_p90'][0] == pytest.approx(5.)
    assert result['checkerboard_abs_pct_p50_p90'][0] < 1e-9
    missing = compare_poses(trace, t[[0, 2, 3]], wc[[0, 2, 3]], board[[0, 2, 3]], [.08, .06])
    assert missing['tracks'] == 0 and missing['incomplete'] == 1
    assert compare_poses(trace, t, wc, board, [.02, .02])['outside_board'] == 1
