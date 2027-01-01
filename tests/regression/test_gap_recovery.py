"""Loss of visual observations must not synthesize a stationary robot."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.frontend.feature_manager import FeatureManager
from openvio_slam.frontend.undistortion import PinholeCameraModel
from openvio_slam.imu.timeline import ImuTimeline
from openvio_slam.utils.so3 import log_map


def test_camera_marginal_and_frame_numbers_survive_track_reset():
    model = PinholeCameraModel(dict(fx=510, fy=510, cx=320, cy=240))
    estimator = MSCKF({}, model, dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
    state = estimator.state
    features = FeatureManager({}, model)
    point = np.array([[25., 42.]], dtype=np.float32)
    desc = np.zeros((1, 32), dtype=np.uint8)
    def seed():
        return features.process_frame(None, [], [], point, desc, 12)[1][0]

    first = seed()
    estimator.augment_state(1)
    estimator.propagate(np.zeros(3), np.array([0., 0., 9.81]), .01)
    expected = state.P[:15, :15].copy()
    features.clear_tracks()
    state.clear_camera_window()
    assert state.n_cameras == features.n_active == 0
    assert features.current_pts.shape == (0, 2)
    np.testing.assert_array_equal(state.P, expected)
    second = seed()
    estimator.augment_state(2)
    assert first.id != second.id
    assert second.first_frame == state.camera_window[0].frame_id == 2


def test_recovery_while_moving_propagates_every_step_without_stale_zupt(monkeypatch):
    pytest.importorskip('rclpy')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / 'openvio_slam/ros'))
    from vio_node import OpenVIOSLAMNode
    from openvio_slam.constraints.zupt import ZUPTDetector
    from threading import Lock

    node = Mock(_initialized=True, _max_coast_ns=1_500_000_000, _camera_recoveries=0,
                _timeline=ImuTimeline(), _lock=Lock(), _zupt=ZUPTDetector({}),
                _visual_flow_valid=True, _last_visual_flow_px=0., _last_zupt_applied=True,
                _zupt_visual_flow_thresh=1.)
    node._planar.get_pseudo_measurements.return_value = []
    node._integrate_sample = lambda *a: OpenVIOSLAMNode._integrate_sample(node, *a)
    node._msckf = MSCKF({}, SimpleNamespace(fx=510., fy=510.), dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
    state = node._msckf.state
    state.p_GI[:] = [3., 0., 0.]
    state.v_GI[:] = [1., 0., 0.]
    node._msckf.augment_state(5)
    gyro, accel = np.array([0., 0., .2]), np.array([0., 0., 9.81])
    for i in range(101):
        node._timeline.add(1_000_000_000 + i * 10_000_000, gyro, accel)
        if i == 0:
            assert node._timeline.take(1_000_000_000, 0) == (False, [])
    assert OpenVIOSLAMNode._advance_to(node, SimpleNamespace(sec=1, nanosec=965_000_000), 0)
    node._spatial.clear.assert_called_once()
    assert node._camera_recoveries == 1 and node._timeline.resets == 0
    assert node._prev_img is None and not node._visual_flow_valid
    assert not node._last_zupt_applied and state.n_cameras == 0
    node._feature_mgr.clear_tracks.assert_called_once()
    np.testing.assert_allclose(state.p_GI, [3.965, 0., 0.], atol=1e-10)
    np.testing.assert_allclose(log_map(state.R_GI), [0., 0., .193], atol=1e-10)
    assert np.linalg.eigvalsh(state.P).min() >= -1e-12


@pytest.mark.parametrize('duration,limit,reason', [
    (510, 500, 'image_gap'), (1500, 1500, None), (1510, 1500, 'image_gap')])
def test_recovery_requires_coverage_and_is_bounded(duration, limit, reason):
    t = ImuTimeline()
    t.add(1, 0., 0.)
    t.take(1, 0)
    for i in range(10, duration+1, 10):
        t.add(1 + i*10**6, 0., 0.)
    args = dict(timeout=0, max_image_gap_ns=limit*10**6)
    assert t.take(1 + (duration+10)*10**6, **args) is None
    assert t.cursor == 1
    reset, steps = t.take(1 + duration*10**6, **args)
    assert reset == bool(reason)
    if reason:
        assert t.last_reset == (reason, duration*10**6)
    else:
        assert len(steps) == duration // 10
    t.add(t.cursor + 60_000_000, 0., 0.)
    assert t.take(t.latest, **args) == (True, [])
    assert t.last_reset == ('imu_gap', 60_000_000)


def test_motion_keeps_imu_history_without_unusable_constraint_work(monkeypatch):
    pytest.importorskip('rclpy')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / 'openvio_slam/ros'))
    from vio_node import OpenVIOSLAMNode
    from openvio_slam.constraints.zupt import ZUPTDetector
    from threading import Lock

    detector = ZUPTDetector({})
    detector.consistent_window = Mock(wraps=detector.consistent_window)
    node = Mock(_initialized=True, _lock=Lock(), _zupt=detector, _visual_flow_valid=True,
                _last_visual_flow_px=2., _zupt_visual_flow_thresh=1.)
    node._planar.enabled = False
    node._msckf.state.p_GI = node._msckf.state.v_GI = np.zeros(3)
    sample = (np.zeros(3), np.array([0., 0., 9.81]), .01, .01)
    for _ in range(detector.window_size-1):
        OpenVIOSLAMNode._integrate_sample(node, *sample)
    detector.consistent_window.assert_not_called()
    node._planar.get_pseudo_measurements.assert_not_called()
    node._msckf.update_zero_velocity.assert_not_called()
    node._last_visual_flow_px = 0.
    OpenVIOSLAMNode._integrate_sample(node, *sample)
    detector.consistent_window.assert_called_once()
    node._msckf.update_zero_velocity.assert_called_once_with(detector.zupt_noise)
