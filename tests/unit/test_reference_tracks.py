"""Display geometry, independent of recordings and of the estimator update."""
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.frontend.limits import MapLimits
from openvio_slam.map.reference_tracks import ReferenceTracks
from openvio_slam.map.triangulator import Triangulator


def scene():
    tracks = ReferenceTracks(MapLimits(.35, 1.5, 2., 3., 4))
    intrinsics = np.array([[250., 0., 160.], [0., 260., 120.], [0., 0., 1.]])
    points = np.array([[.2, -.1, 1.2], [-.2, .05, .6], [.01, .12, .95]])
    arm = np.array([.04, .02, .1])
    ic = Rotation.from_euler('y', .2).as_matrix()
    observer = NS(ic=ic, arm=arm, FIT_NS=15_000_000_000)
    anchor = NS(reference=object(), reference_GC=ic, K=intrinsics, pair=None)
    motion = NS(attitude_anchor=anchor, observer=observer, reference_match=None)
    world = points @ ic.T

    def frame(i, x, ids=(0, 1, 2), *, moving=True, offset=0., depth=1.):
        motion.ns = anchor.check_ns = i*70_000_000
        center = np.array([x+offset, 0., 0.])
        motion.rotation = Rotation.from_euler('z', x).as_matrix()
        motion.position = center-motion.rotation @ arm
        local = (world-[x, 0., 0.]) @ motion.rotation @ ic
        image = local @ intrinsics.T
        pixels = image[:, :2]/image[:, 2:]
        if i == 1:
            anchor.points = pixels
        else:
            anchor.match_ids = np.asarray(ids)
            anchor.pair = anchor.points[list(ids)], pixels[list(ids)]
            motion.reference_match = np.zeros(3), np.array([x, 0., 0.]), depth
        return tracks.update(i, motion, moving=moving)

    assert frame(1, 0.) is None
    return frame, tracks, motion, world


def test_long_baseline_with_missing_reordered_corners_and_one_scale():
    frame, tracks, motion, world = scene()
    assert frame(24, .03, (1, 2, 0), depth=1.1) is None
    assert frame(30, .06, (2, 0)) is None
    features, views = frame(36, .09, (2, 1, 0), offset=.005)
    assert [f.id for f in features] == [0, 2]
    assert [v.frame_id for v in views] == [1, 24, 30, 36]
    np.testing.assert_allclose(views[-1].p_GC, motion.position+motion.rotation @ motion.observer.arm)
    for f in features:
        assert [i for i, _ in f.observations] == [1, 24, 30, 36]
        point = Triangulator().triangulate_dlt(
            [(v.R_GC, v.p_GC) for v in views], [xy for _, xy in f.observations])
        np.testing.assert_allclose(point, world[f.id]+[.005, 0., 0.], atol=1e-10)
    tracks.emitted.add(2)
    more, _ = frame(42, .12)
    assert [f.id for f in more] == [0]
    assert len(tracks.history) == 3


def test_busy_or_still_duplicate_unconfirmed_expired_and_reseeded_views():
    frame, tracks, motion, _ = scene()
    frame(5, .03, moving=False)
    frame(10, .03, offset=.05)
    frame(15, 0., offset=.02)
    assert not tracks.history
    frame(20, .03)
    frame(25, .031)
    assert len(tracks.history) == 1
    frame(30, .06)
    motion.ns += 1
    assert tracks.update(31, motion, moving=True) is None
    assert frame(300, .09) is None
    assert len(tracks.history) == 1
    tracks.emitted.add(1)
    motion.attitude_anchor.reference = object()
    frame(305, .12)
    assert not tracks.history and not tracks.emitted


def test_widest_pair_range_diagnostic_uses_camera_axes_and_interior_view():
    pytest.importorskip('rclpy')
    from tools.benchmarking.profile_mapping import ray_pairs
    rotations = Rotation.from_euler('y', [0., .2, .1]).as_matrix()
    centers = np.array([[-.05, 0., 0.], [.05, 0., 0.], [-.05, 0., 0.]])
    xyz = (rotations @ (np.array([0., 0., 1.])-centers)[..., None])[..., 0]
    angles, baseline, bound = ray_pairs(rotations, centers, (xyz[:, :2]/xyz[:, 2:])[None])
    assert angles[0] == pytest.approx(np.degrees(2*np.arctan(.05)))
    assert baseline[0] == pytest.approx(.1)
    assert bound[0] == pytest.approx(np.hypot(.05, 1.))
