"""Indoor15 shares one finite flow budget without changing pose correspondences."""
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from openvio_slam.frontend.klt_tracker import KLTTracker
from openvio_slam.frontend.orb_extractor import ORBExtractor
from openvio_slam.map.spatial_tracks import SpatialTracks


CAMERA = SimpleNamespace(rectified_to_normalized=lambda pt: pt / 100)
GRAY = np.zeros((240, 320), np.uint8)


def make_tracks():
    config = dict(max_active=80, n_features=80, fast_threshold=25)
    tracks = SpatialTracks(config, ORBExtractor(config), 4, 12)
    # Deterministic candidates, spread across the grid.
    tracks.fast = Mock()
    tracks.fast.detect.return_value = [
        cv2.KeyPoint(x, y, 7, response=50.) for x in range(20, 305, 20) for y in range(20, 225, 20)]
    return tracks


def update(tracks, frame, n, moving=True, busy=False):
    primary = np.tile(np.float32([20, 20]), (n, 1))
    return tracks.update(frame, GRAY, primary, CAMERA, moving=moving, busy=busy)


def test_spatial_uses_vacancies_and_releases_them_on_refill():
    tracks = make_tracks()
    for n in [0, 78, 80]:
        update(tracks, 1, n)
    update(tracks, 1, 50, moving=False)
    update(tracks, 1, 50, busy=True)
    tracks.fast.detect.assert_not_called()
    update(tracks, 2, 50)
    assert tracks.n_active == 24
    for frame in range(3, 6):
        tracks.advance(frame, tracks.points, np.ones(tracks.n_active, bool), GRAY.shape, CAMERA)
        batch = update(tracks, frame, 71 if frame == 5 else 50)
    assert tracks.n_active == 9
    assert len(batch) == 15 and all(t.n_observations == 4 for t in batch)
    assert [i for i, _ in batch[0].observations] == [2, 3, 4, 5]
    assert update(tracks, 6, 80, busy=True) == []
    assert tracks.n_active == 0
    assert update(tracks, 7, 80) == []


def test_spatial_prefers_empty_cells_and_keeps_neighbors_separate():
    tracks = make_tracks()
    tracks.fast.detect.return_value = [cv2.KeyPoint(x, 20, 7, response=r)
                                       for x, r in [(20, 99), (45, 90), (88, 80), (90, 70),
                                                    (110, 65), (150, 40), (210, 30), (318, 90)]]
    update(tracks, 1, 77)
    np.testing.assert_array_equal(tracks.points[:, 0], [88, 150, 210])
    tracks.advance(2, np.float32([[np.nan, 0], [320, 100], [120, 20]]),
                   [True, True, False], GRAY.shape, CAMERA)
    assert update(tracks, 2, 70) == []
    tracks.fast.detect.assert_called_once()
    assert tracks.n_active == 0
    update(tracks, 5, 70)
    # The 70 existing points already fill the first cell, excluding x=45.
    np.testing.assert_array_equal(tracks.points[:, 0], [88, 150, 210, 110])
    tracks.clear()
    assert tracks.n_active == 0 and not tracks.retired
    update(tracks, 1, 77)
    assert tracks.n_active == 3


def test_spatial_retires_at_clone_limit():
    tracks = make_tracks()
    update(tracks, 1, 77)
    for frame in range(2, 13):
        tracks.advance(frame, tracks.points, [True]*3, GRAY.shape, CAMERA)
        batch = update(tracks, frame, 77, moving=False)
    assert tracks.n_active == 0
    assert [t.n_observations for t in batch] == [12]*3


def test_spatial_requires_explicit_cap():
    with pytest.raises(ValueError, match='max_active'):
        SpatialTracks({}, None, 4, 12)


def test_one_flow_call_and_only_primary_points_vote(monkeypatch):
    primary = np.arange(16, dtype=np.float32).reshape(-1, 2)
    extra = np.float32([[80, 90], [95, 75]])
    pts = np.concatenate((primary, extra))
    flow = Mock(return_value=((pts+1).reshape(-1, 1, 2), np.ones((10, 1), np.uint8), None))
    ransac = Mock(return_value=(np.eye(3), np.uint8([0]+[1]*7)))
    monkeypatch.setattr(cv2, 'calcOpticalFlowPyrLK', flow)
    monkeypatch.setattr(cv2, 'findFundamentalMat', ransac)
    out, valid, tail, ok = KLTTracker().track_split(GRAY, GRAY, primary, extra)
    flow.assert_called_once()
    np.testing.assert_array_equal(flow.call_args.args[2][:, 0], pts)
    np.testing.assert_array_equal(ransac.call_args.args[0], primary)
    assert len(valid) == 8 and not valid[0] and np.isnan(out[0]).all()
    assert ok.all()
    np.testing.assert_array_equal(tail, extra+1)


def test_replay_pacing_preserves_all_events_and_rebases_after_overrun(monkeypatch):
    pytest.importorskip('rclpy')
    from tools.benchmarking import profile_mapping as profile

    clock = Mock()
    clock.perf_counter.side_effect = [0., .01, 1., 1.01]
    monkeypatch.setattr(profile, 'time', clock)
    events = [(0, '/image'), (1, '/imu'), (2, '/image'), (3, '/image'), (4, '/image')]
    assert list(profile.Indoor15Events(events)) == events
    assert [call.args[0] for call in clock.sleep.call_args_list] == pytest.approx([1/15-.01]*2)


def test_motion_ranking_prefers_weaker_changing_patch_with_same_displacement():
    tracks = make_tracks()
    image = GRAY.copy()
    prior = GRAY.copy()
    # Same patch geometry and displacement, fourfold contrast difference.
    for x, intensity in [(40, 200), (120, 50)]:
        image[76:84, x-4:x+4] = intensity
        prior[76:84, x-6:x+2] = intensity
    tracks.fast.detect.return_value = [cv2.KeyPoint(40, 80, 7, response=150),
                                       cv2.KeyPoint(120, 80, 7, response=35)]
    for previous in [None, image, image[:100]]:
        picked = list(tracks._select(image, [], 1, previous))
        np.testing.assert_array_equal(picked, [[40, 80]])
    picked = list(tracks._select(image, [], 1, prior))
    np.testing.assert_array_equal(picked, [[120, 80]])


def test_motion_ranking_shares_the_cap_and_honors_exclusions():
    tracks = make_tracks()
    tracks.fast.detect.return_value = [
        cv2.KeyPoint(x, 20, 7, response=50.) for x in [20, 40, 80, 81, 110, 140, 160, 220]]
    prior = np.full_like(GRAY, 255)
    primary = np.tile(np.float32([20, 20]), (77, 1))
    tracks.update(1, GRAY, primary, CAMERA, moving=True, busy=False, previous=prior)
    assert len(primary) + tracks.n_active == 80
    # First cell is full, and x=81 is within 10 px of x=80.
    np.testing.assert_array_equal(tracks.points[:, 0], [80, 110, 140])


def test_no_patch_work_without_candidates_or_when_busy(monkeypatch):
    tracks = make_tracks()
    prior = GRAY.copy()
    tracks.fast.detect.return_value = ()
    score = Mock(side_effect=AssertionError('unexpected patch work'))
    monkeypatch.setattr(tracks, '_motion_order', score)
    for frame, busy, moving in [(1, True, True), (2, False, False), (3, False, True)]:
        tracks.update(frame, GRAY, np.float32([[10, 20]]), CAMERA, moving=moving,
                      busy=busy, previous=prior)
    tracks.fast.detect.assert_called_once()
    score.assert_not_called()
    assert tracks.n_active == 0
