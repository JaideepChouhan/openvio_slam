"""Contracts for the opt-in compute and sparse geometry limits."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.frontend.feature_manager import FeatureManager
from openvio_slam.frontend.limits import FramePacer, MapLimits
from tools.indoor_report import board_depth


def stamp(ns):
    sec, nanosec = divmod(ns, 10**9)
    return SimpleNamespace(sec=sec, nanosec=nanosec)


def test_pacer_rate_jitter_and_no_catchup():
    p = FramePacer(15)
    assert sum(p.accept(stamp(round(i*1e9/30))) for i in range(300)) == 150
    assert p.skipped == 150
    assert p.accept(stamp(15_000_000_000))
    assert not p.accept(stamp(15_001_000_000))
    p = FramePacer(15)
    assert all(p.accept(stamp(round(i*1e9/15)+i % 2*8_000_000)) for i in range(150))


@pytest.mark.parametrize('rate', [0, -1, float('nan'), True, 500])
def test_bad_rate(rate):
    with pytest.raises(ValueError):
        FramePacer(rate)


@pytest.mark.parametrize('limit,expected', [(5, 5), (None, 8)])
def test_refill_bounds_total_population(limit, expected):
    mgr = FeatureManager(dict(min_features=4, max_active=limit),
                         SimpleNamespace(rectified_to_normalized=lambda x: x))
    new = np.arange(8).reshape(4, 2)
    desc = np.zeros((4, 32), np.uint8)
    for _ in range(2):
        mgr.process_frame(None, mgr.current_pts, np.ones(mgr.n_active, bool), new, desc, 12)
    assert mgr.n_active == expected
    with pytest.raises(ValueError):
        FeatureManager(dict(min_features=4, max_active=3), None)


def test_map_depth_and_pixel_errors_checked_in_every_view():
    limits = MapLimits(.35, 1.5, 2, 3, 4)
    camera = SimpleNamespace(fx=500, fy=600)
    poses = [(np.eye(3), np.zeros(3))]*4
    uv = np.zeros((4, 2))
    for z in [.35, 1.5]:
        assert limits.accepts(np.array([0., 0., z]), poses, uv, camera)
    point = np.array([0., 0., 1.])
    assert not limits.accepts(point, poses[:3], uv[:3], camera)
    assert not limits.accepts(point, poses, uv[:3], camera)
    for dz in [-.51, .66, 2.]:
        moved = poses[:-1]+[(np.eye(3), np.array([0, 0, dz]))]
        assert not limits.accepts(point, moved, uv, camera)
    uv[-1, 1] = .0051
    assert not limits.accepts(point, poses, uv, camera)
    with pytest.raises(ValueError):
        MapLimits(1., .75, 2., 3., 4)


def test_perfect_dlt_and_degenerate_baseline(monkeypatch):
    pytest.importorskip('rclpy')
    root = Path(__file__).resolve().parents[2]
    monkeypatch.syspath_prepend(str(root/'openvio_slam/ros'))
    from vio_node import OpenVIOSLAMNode as Node
    poses = [(np.eye(3), np.array([x, 0., 0.])) for x in np.arange(4)*.015]
    point = np.array([.03, .01, .65])
    obs = [(point-p)[:2]/point[2] for _, p in poses]
    np.testing.assert_allclose(Node._triangulate_dlt(poses, obs, rank_check=True), point)
    assert Node._triangulate_dlt(poses[:1]*4, obs[:1]*4, rank_check=True) is None
    node = Mock()
    node.get_parameter.return_value.value = str(root/'config/indoor15.yaml')
    cfg = Node._load_config(node)
    assert cfg['frontend']['max_active'] == 80
    assert node._map_limits.min_views == 4
    assert node._pacer.period_ns == round(1e9/15)
    assert node._imu_phase is True
    assert node._anchor_enabled is True
    assert node._position_anchor is True
    assert node._align_heading is True
    assert cfg["constraints"]["confirm_stops"] is True
    assert node._view_recovery is True
    assert node._scale_ramp is True
    assert node._reference_mapping is True
    assert node._spatial_mapping is True
    assert node._spatial_ranking == "contrast_motion"
    node.get_parameter.return_value.value += '.missing'
    with pytest.raises(FileNotFoundError):
        Node._load_config(node)


def test_reference_plane_excludes_background_and_handles_tilt():
    k = np.diag([500., 510., 1.])
    wc = Rotation.from_euler('y', [30., 30.], degrees=True)
    board = np.array([[0., 0., .6]]*2)
    samples = np.array([[50., 0., .65, 5], [250., 0., 1., 4]])
    z, estimate = board_depth(samples, k, wc, board, np.array([.08, .06]))
    np.testing.assert_allclose(z, [.6/(1-.1*np.tan(np.pi/6))])
    np.testing.assert_allclose(estimate, [.65])


def test_live_trace_undoes_offset_and_excludes_recording_edges():
    from tools.live_trace import summarize
    stamps = {'/camera_info': [10, 20, 30, 40, 50, 60], '/odom': [17, 37, 47]}
    t, report = summarize(stamps, -3)
    np.testing.assert_array_equal(t, [20, 40, 50])
    assert report['camera_in_odom_span'] == 4
    assert report['camera_without_pose'] == report['camera_inside_largest_pose_gap'] == 1
    with pytest.raises(ValueError):
        summarize(stamps, 12)


def test_imu_clock_sets_phase_despite_missing_startup_frames():
    ns = [round(i*1e9/25) for i in range(250)]
    def selected(start):
        p = FramePacer(15)
        p.anchor(10_000_000)
        p.anchor(30_000_000)  # later packets cannot rephase the clock
        return [t for t in ns[start:] if p.accept(stamp(t)) and t >= 2_000_000_000]
    assert selected(0) == selected(4) == selected(7)
    assert len(selected(0)) == 120


def test_native_phone_cadence_and_pacing_after_silence():
    p = FramePacer(15)
    p.anchor(0)
    # Camera delivers 25 Hz, browser publishes 3 out of every 5.
    for i in range(60):
        for ms in (0, 40, 120):
            assert p.accept(stamp((i*200 + ms)*10**6))
    assert p.accept(stamp(22_000_000_000))
    assert not p.accept(stamp(22_000_000_000))
    assert not p.accept(stamp(21_990_000_000))
    assert not p.accept(stamp(22_001_000_000))
    assert sum(p.accept(stamp(22_000_000_000 + round(i*1e9/30)))
               for i in range(1, 301)) <= 151


def test_sparse_map_skip_accounts_for_reprojection_tolerance():
    limits = MapLimits(.35, 1.5, 2., 3., 4)
    camera = SimpleNamespace(fx=500., fy=520.)
    def window(length):
        return [SimpleNamespace(p_GC=np.array([x, 0., 0.]))
                for x in np.linspace(0., length, 5)]
    assert not limits.has_baseline(window(.004), camera)
    # Ten mm could pass after accounting for measurement errors.
    assert limits.has_baseline(window(.010), camera)
    assert limits.has_baseline(window(.04), camera)
    loose = MapLimits(.35, 1.5, .5, 3., 4)
    assert loose.has_baseline(window(0.), camera)


def test_position_reference_requires_attitude_reference(tmp_path):
    pytest.importorskip('rclpy')
    from openvio_slam.ros.vio_node import OpenVIOSLAMNode

    path = tmp_path/'profile.yaml'
    path.write_text('estimator:\n  visual_velocity_scale_ramp: "true"\n')
    node = Mock()
    node.get_parameter.return_value.value = str(path)
    with pytest.raises(ValueError, match='visual_velocity_scale_ramp must be boolean'):
        OpenVIOSLAMNode._load_config(node)
    path.write_text('estimator:\n  position_anchor: true\n')
    with pytest.raises(ValueError, match='position_anchor requires attitude_anchor'):
        OpenVIOSLAMNode._load_config(node)
    path.write_text('estimator:\n  view_recovery: true\n')
    with pytest.raises(ValueError, match='view_recovery requires position_anchor'):
        OpenVIOSLAMNode._load_config(node)
    path.write_text('map:\n  reference_tracks: "true"\n')
    with pytest.raises(ValueError, match='reference_tracks must be boolean'):
        OpenVIOSLAMNode._load_config(node)
    path.write_text('map:\n  reference_tracks: true\n')
    OpenVIOSLAMNode._load_config(node)
    assert node._reference_mapping is False
    assert node._spatial_mapping is False
    assert node._spatial_ranking == "grid"
    path.write_text('map:\n  spatial_ranking: unknown\n')
    with pytest.raises(ValueError, match="spatial_ranking"):
        OpenVIOSLAMNode._load_config(node)
    path.write_text('map:\n  spatial_tracks: "true"\n')
    with pytest.raises(ValueError, match='spatial_tracks must be boolean'):
        OpenVIOSLAMNode._load_config(node)
