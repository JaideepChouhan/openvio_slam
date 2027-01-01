import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.benchmarking.object_depth import plane_depth, score


K = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
FACE = [[250, 190], [390, 190], [390, 290], [250, 290]]


def test_moving_camera_recovers_optical_depth_in_original_view():
    r = Rotation.from_euler('y', [0., .10, -.06])
    # Three cameras observing a face half a metre from the first camera.
    # The last ray intersects the plane beyond the right edge of the object.
    xyz = np.array([[0., 0., .5], [0., 0., .5], [.08, 0., .5]])
    origins = np.array([[0., 0., 0.], [.05, .02, .06], [-.02, 0., .1]])
    camera = r.inv().apply(xyz-origins)
    projected = camera @ K.T
    pixels = projected[:, :2]/projected[:, 2:]
    # Choose a board orientation distinct from the reference camera.
    ref = Rotation.from_rotvec([.1, -.2, .7])
    t = np.array([.03, .05, .9])
    ok, depth = plane_depth(pixels, K, ref*r, r.inv().apply(t-origins), ref, t, FACE, .5)
    np.testing.assert_array_equal(ok, [True, True, False])
    np.testing.assert_allclose(depth, camera[:, 2])


def test_score_does_not_select_by_estimated_depth_or_fill_missing_poses():
    ns = np.array([1_800_000_000_000_000_000], dtype=np.int64)
    trace = dict(map_image_ns=ns+[0, 0, 1], map_initial_depth=np.array([1., .5, .5]),
                 map_uv_depth_views=np.array([[320., 240., .6, 4], [251., 240., .5, 4],
                                               [320., 240., .5, 4]]))
    args = trace, ns, Rotation.identity(1), np.array([[0., 0., 1.]]), K
    out = score(*args, ns[0], FACE, .5, 6.)
    assert out['unmatched'] == 1 and out['admitted'] == 3
    assert out['initial']['n'] == out['revised']['n'] == 1
    assert out['initial']['signed_median_pct'] == pytest.approx(100.)
    assert out['revised']['signed_median_pct'] == pytest.approx(20.)
    with pytest.raises(ValueError, match='Missing pose'):
        score(*args, ns[0]+1, FACE, .5, 6.)
    trace['map_image_ns'] = ns+[1, 2, 3]
    assert score(*args, ns[0], FACE, .5, 6.)['initial'] == {'n': 0}


def test_live_depth_trace_matches_original_image_and_applies_only_revisions():
    from io import BytesIO
    from types import SimpleNamespace as NS
    from tools.benchmarking.live_depth import DepthTrace

    node = NS(_frame_id=0, _initialized=True, _camera_offset_ns=-100,
              _motion=NS(active=True), _spatial=NS(n_active=5), _feature_mgr=NS(n_active=10), _map_pts_count=0,
              _camera_model=NS(cx=320., cy=240., fx=500., fy=500.))
    trace = DepthTrace()
    trace.attach(node)

    def process(n, stamp, gray):
        n._frame_id += 1
        if n._frame_id == 2:
            poses = [(np.eye(3), np.array([0., 0., .2]))] * 2
            slot = n._map_trace(np.array([0., 0., .7]), poses, [(1, (.1, 0.)), (2, (.2, 0.))])
            n._map_pts_count += 1
            n._map_scale_trace([slot], [1.2])

    for t in [25, 90]:
        trace.process(process, node, NS(sec=1, nanosec=t), None)
    stream = BytesIO()
    trace.save(stream)
    stream.seek(0)
    with np.load(stream) as z:
        assert z["spatial_tracks"].tolist() == [5, 5]
        assert z['map_image_ns'].tolist() == [1_000_000_125]
        assert z['map_admit_ns'].tolist() == [1_000_000_190]
        np.testing.assert_array_equal(z['map_ray_ns'], z['image_ns'])
        np.testing.assert_allclose(z['map_initial_depth'], [.5])
        np.testing.assert_allclose(z['map_uv_depth_views'], [[370., 240., .6, 2.]])


def test_coverage_counts_a_revisited_patch_once_in_the_reference_view():
    stamps = np.array([12, 25, 35])
    # 4 cm rightward translation shifts the same physical point 40 px left.
    trace = dict(map_image_ns=stamps, map_initial_depth=np.ones(3),
                 map_uv_depth_views=np.array([[285., 210., .8, 4], [245., 210., .4, 4],
                                               [370., 270., .7, 4]]))
    board = np.array([[0., 0., 1.], [-.04, 0., 1.], [0., 0., 1.]])
    out = score(trace, stamps, Rotation.identity(3), board, K, 12, FACE, .5, 6.)
    assert out['occupied_cells'] == 2
    assert sum(map(sum, out['face_grid'])) == out['revised']['n'] == 3
    assert max(map(max, out['face_grid'])) == 2
