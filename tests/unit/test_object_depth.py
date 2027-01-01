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
