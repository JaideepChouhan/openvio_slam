from pathlib import Path
from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from openvio_slam.imu.initializer import VIOInitializer
from openvio_slam.utils.quaternion import quat_to_rot


def averaged(accel):
    init = VIOInitializer(dict(static_init_duration=1.))
    for _ in range(100):
        init.add_imu_measurement([0., 0., .01], accel, .01)
    return init


@pytest.mark.parametrize("direction", [*np.eye(3), *-np.eye(3), [1., -2., 3.]])
def test_gravity_alignment(direction):
    a = np.array(direction) * 9.81 / np.linalg.norm(direction)
    init = averaged(a)
    assert init.ready and not init.is_initialized()
    with pytest.raises(RuntimeError):
        init.get_initial_state()
    init.confirm_stationary(True)
    state = init.get_initial_state()
    r = quat_to_rot(state["q_GI"])
    assert np.linalg.det(r) == pytest.approx(1.)
    np.testing.assert_allclose(r @ a, [0., 0., 9.81], atol=1e-10)
    assert state["scale"] is None


def test_variation_invalid_data_and_motion_cancel_window():
    init = VIOInitializer(dict(static_init_duration=1.))
    for i in range(100):
        init.add_imu_measurement(np.zeros(3), [(-1.)**i, 0., 9.81], .01)
    assert not init.ready
    for rate, accel, dt in [(.2, 9.81, .01), (0., 10.5, .01), (0., np.nan, .01),
                            (np.nan, 9.81, .01), (0., 9.81, 0.)]:
        init = averaged([0., 0., 9.81])
        init.add_imu_measurement([rate, 0., 0.], [0., 0., accel], dt)
        init.confirm_stationary(True)
        assert not init.is_initialized()


@pytest.mark.parametrize("tracks,flow,expected", [(14, 0., False), (16, 3., False), (16, .2, True)])
def test_visual_gate(monkeypatch, tracks, flow, expected):
    pytest.importorskip('rclpy')
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / 'openvio_slam/ros'))
    from vio_node import OpenVIOSLAMNode
    init = averaged([0., 0., 9.81])
    node = Mock(_initialized=False, _initializer=init, _anchor_generation=None, _velocity_pub=None,
                _zupt_min_features=15, _zupt_visual_flow_thresh=1., _lock=Lock())
    xy = np.zeros((20, 2))
    node._orb.detect_and_describe.return_value = xy, None
    node._klt.track.return_value = xy + flow, np.arange(20) < tracks
    for ns in (0, 400_000_000, 500_000_000):
        assert not node._initialized
        stamp = SimpleNamespace(sec=1, nanosec=ns)
        OpenVIOSLAMNode._process_frame_init(node, stamp, np.zeros((10, 10)))
    assert node._initialized == expected
    assert node._msckf.initialize_from.called == expected


@pytest.mark.parametrize('enabled', [False, True])
def test_radial_conditioning_requires_opt_in(enabled):
    from openvio_slam.estimator.msckf import MSCKF
    init = VIOInitializer(dict(static_init_duration=1., condition_on_gravity=enabled))
    for _ in range(100):
        init.add_imu_measurement(np.zeros(3), [0., 0., 9.95], .01)
    init.confirm_stationary(True)
    filt = MSCKF({}, SimpleNamespace(fx=510., fy=510.), dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
    state = init.get_initial_state()
    filt.initialize_from(state)
    np.testing.assert_array_equal(state['b_a'], np.zeros(3))
    np.testing.assert_allclose(filt.state.b_a[:2], 0.)
    if enabled:
        assert 0 < filt.state.b_a[2] < .14
    else:
        assert filt.state.b_a[2] == 0
