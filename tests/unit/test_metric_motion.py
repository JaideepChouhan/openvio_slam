from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.state import VIOState
from openvio_slam.estimator.visual_velocity import VisualVelocity


def rig(arm=(0., 0., 0.)):
    s = VIOState(max_window_size=4)
    o = VisualVelocity(np.eye(3), np.array(arm), np.zeros(3), startup_s=.3)
    m = MetricMotion(s, o, SimpleNamespace(max_depth_m=1.5), 0)
    return m, s, o


def frame(m, s, o, step, depth=None):
    ns = m.ns + 50_000_000
    s.augment_with_camera(ns, o.ic, o.arm)
    o.step = step
    if o.lever_step is None:
        o.lever_step = np.zeros(3)
    if depth is not None:
        o.fit.append((ns, 1., 1., 1.))
    m.update(ns, s, None if depth is None else SimpleNamespace(depth_m=depth))


def test_bootstrap_limits_correction_and_keeps_filter_and_twist_separate():
    m, s, o = rig()
    for _ in range(10):
        frame(m, s, o, np.array([.01, 0., 0.]))
    assert not m.active
    frame(m, s, o, np.zeros(3), .6)
    assert m.active
    assert m.position[0] == pytest.approx(.05*.05)
    np.testing.assert_array_equal(m.velocity, np.zeros(3))
    np.testing.assert_array_equal(s.p_GI, np.zeros(3))
    np.testing.assert_array_equal(s.v_GI, np.zeros(3))
    np.testing.assert_array_equal(s.camera_window[-1].p_GC, np.zeros(3))
    assert len(m.cameras(s)) == 1


def test_local_map_uses_one_scale_and_follows_the_continuous_output_in_fallback():
    m, s, o = rig()
    for _ in range(8):
        frame(m, s, o, np.array([.01, 0., 0.]), .6)
    frame(m, s, o, np.array([.01, 0., 0.]), .3)
    assert m.active  # Mapping's 35 cm near cutoff does not discard motion.
    views = m.cameras(s)
    assert len(views) == 4
    np.testing.assert_allclose(np.diff([v.p_GC[0] for v in views]), .003)
    np.testing.assert_allclose(views[-1].p_GC, m.position)
    np.testing.assert_allclose(m.velocity, [.06, 0., 0.])
    last = m.position.copy()
    s.p_GI[0] += .025
    frame(m, s, o, None)
    assert not m.active and not m.window
    # The 2.5 cm raw correction at zero velocity is rate-limited.
    np.testing.assert_allclose(m.position, last+[.0025, 0., 0.])
    np.testing.assert_array_equal(m.velocity, np.zeros(3))
    np.testing.assert_allclose(m.cameras(s)[-1].p_GC, m.position)
    frame(m, s, o, np.zeros(3))
    assert not m.active


def test_rotating_lever_arm_does_not_create_body_translation():
    m, s, o = rig((.1, 0., .1))
    turn = Rotation.from_euler('y', .05)
    o.R = turn.as_matrix()
    s.q_GI = turn.as_quat()[[3, 0, 1, 2]]
    o.lever_step = o.R @ o.arm - o.arm
    frame(m, s, o, o.lever_step/.6, .6)
    np.testing.assert_allclose(m.position, 0., atol=1e-12)
    np.testing.assert_allclose(m.velocity, 0., atol=1e-12)
    np.testing.assert_allclose(m.cameras(s)[-1].p_GC, o.R @ o.arm)


def test_out_of_range_conflict_expiry_and_bounded_attitude():
    m, s, o = rig()
    o.R = Rotation.from_euler('z', 15., degrees=True).as_matrix()
    frame(m, s, o, np.zeros(3), 2.)
    assert not m.active
    np.testing.assert_array_equal(m.rotation, np.eye(3))
    frame(m, s, o, np.zeros(3), .6)
    assert np.rad2deg(Rotation.from_matrix(m.rotation).magnitude()) == pytest.approx(2.)
    o.conflicts = 2
    frame(m, s, o, np.zeros(3))
    assert not m.active
    o.conflicts = 0
    frame(m, s, o, np.zeros(3), .6)
    assert m.active
    o.fit[-1] = (m.ns-o.FIT_NS, 1., 1., 1.)
    frame(m, s, o, np.zeros(3))
    assert not m.active


def test_startup_windows_expand_only_after_valid_scale_and_clear_missing_steps():
    with pytest.raises(ValueError):
        VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3), startup_s=.9)
    _, _, o = rig()
    pts = np.array([(x, y) for x in [-.3, -.1, .1, .3] for y in [-.2, 0., .2]])
    o.observe(0, pts, pts)
    v = 0.
    previous = None
    samples = []
    for i in range(1, 101):
        a = .5*np.sin(i*.26)
        mean = a if previous is None else .5*(a+previous)
        dx = (v+.025*mean)*.05
        v += .05*mean
        previous = a
        o.integrate(np.zeros(3), np.array([a, 0., 9.81]), .05)
        sample = o.observe(i*50_000_000, pts, pts-[dx/.6, 0.])
        if sample:
            samples.append(sample)
    assert len(samples) > 2
    assert samples[0].end_ns-samples[0].start_ns == 300_000_000
    assert samples[1].end_ns-samples[1].start_ns == 700_000_000
    np.testing.assert_allclose([s.depth_m for s in samples], .6, atol=1.e-10)
    o.observe(6_000_000_000, pts, pts)
    assert o.step is None and o.lever_step is None and not o.fit


def test_ros_uses_output_pose_for_odometry_path_tf_and_body_twist():
    pytest.importorskip('rclpy')
    from unittest.mock import Mock
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Path
    from openvio_slam.ros.vio_node import OpenVIOSLAMNode

    m, s, o = rig()
    o.R = Rotation.from_euler('z', .1).as_matrix()
    frame(m, s, o, np.array([.01, .02, 0.]), .6)
    node = Mock(_motion=m, _local=None, _msckf=SimpleNamespace(state=s), _path=Path())
    node._pub_path.get_subscription_count.return_value = 1
    OpenVIOSLAMNode._publish_odometry(node, Time())
    odom = node._pub_odom.publish.call_args.args[0]
    tf = node._tf_broadcaster.sendTransform.call_args.args[0].transform
    assert node._path.poses[-1].pose == odom.pose.pose
    assert tf.rotation == odom.pose.pose.orientation
    pos = odom.pose.pose.position
    np.testing.assert_allclose([pos.x, pos.y, pos.z], m.position)
    np.testing.assert_allclose([tf.translation.x, tf.translation.y, tf.translation.z], m.position)
    v = odom.twist.twist.linear
    np.testing.assert_allclose([v.x, v.y, v.z], m.rotation.T @ m.velocity)


def begin_continuation():
    m, s, o = rig()
    # A strict fit with two consistent rows. A newly accepted change still
    # supports this scale even though the pooled fit stopped producing samples.
    frame(m, s, o, np.zeros(3), .6)
    o.fit.clear()
    o.fit.extend([(0, 1., .6, .36), (m.ns, 1., .6, .36)])
    o.start_ns = m.ns + 50_000_000
    o.fit.append((o.start_ns, 1., .55, .55**2))
    frame(m, s, o, np.array([.01, 0., 0.]))
    assert m.active and m.continuing
    assert m.scale == pytest.approx(.6)
    np.testing.assert_allclose(m.velocity, [.12, 0., 0.])
    return m, s, o


def test_continuation_keeps_original_deadline_and_releases_on_new_fit():
    m, s, o = begin_continuation()
    original_deadline = m._fit_deadline
    o.start_ns = m.ns + 50_000_000
    o.fit.append((o.start_ns, 1., .57, .57**2))
    frame(m, s, o, np.zeros(3))
    assert m.continuing and m._fit_deadline == original_deadline
    frame(m, s, o, np.zeros(3), .7)
    assert m.active and not m.continuing
    assert m.scale == pytest.approx(.7)


@pytest.mark.parametrize('failure', ['missing', 'conflicts', 'expired', 'range', 'incompatible'])
def test_continuation_fails_closed_and_does_not_restart_itself(failure):
    m, s, o = begin_continuation()
    if failure == 'conflicts':
        o.conflicts = 2
    elif failure == 'range':
        o.relative_depth = 3.
    elif failure == 'expired':
        # The newest support survives past the old fit's expiry.
        m.ns = m._fit_deadline
    elif failure == 'incompatible':
        o.start_ns = m.ns + 50_000_000
        o.fit.append((o.start_ns, 1., 2., 4.))
    frame(m, s, o, None if failure == 'missing' else np.zeros(3))
    assert not m.active and not m.continuing and m.scale is None
    o.relative_depth = 1.
    o.conflicts = 0
    o.start_ns = m.ns + 50_000_000
    o.fit.append((o.start_ns, 1., .6, .36))
    frame(m, s, o, np.zeros(3))
    assert not m.active


def test_continuation_requires_new_admission_and_two_compatible_live_rows():
    m, s, o = rig()
    frame(m, s, o, np.zeros(3), .6)
    o.fit.clear()
    o.fit.extend([(0, 1., .6, .36), (m.ns, 1., .6, .36)])
    o.start_ns = m.ns + 50_000_000
    frame(m, s, o, np.zeros(3))
    assert not m.active  # No new change at the end of this block.
    assert o.prior_deadline_ns(.6, o.FIT_NS) == o.FIT_NS
    assert o.prior_deadline_ns(.6, o.FIT_NS + 1) is None
    o.fit[0] = (0, 1., 2., 4.)
    assert o.prior_deadline_ns(.6, m.ns) is None


def test_fallback_limits_correction_norm_without_limiting_physical_speed():
    m, s, o = rig()
    s.v_GI[:] = [.4, .1, 0.]
    travel = s.v_GI * .05
    s.p_GI += travel + np.array([.03, -.04, 0.])
    raw = s.p_GI.copy()
    frame(m, s, o, None)
    np.testing.assert_allclose(m.position, travel + [.0015, -.002, 0.])
    np.testing.assert_array_equal(s.p_GI, raw)
    np.testing.assert_array_equal(m.velocity, s.v_GI)
    # Even before the first scale, map cameras follow the published origin.
    np.testing.assert_allclose(m.cameras(s)[-1].p_GC, m.position)
    for _ in range(19):
        s.p_GI += travel
        frame(m, s, o, None)
    np.testing.assert_allclose(m.position, s.p_GI, atol=1e-12)


def test_pending_correction_survives_reacquisition_without_entering_twist():
    m, s, o = rig()
    frame(m, s, o, np.zeros(3), .6)
    s.p_GI[0] += .025
    frame(m, s, o, None)
    for i in range(1, 11):
        np.testing.assert_allclose(m.position, [.0025*i, 0., 0.], atol=1e-12)
        np.testing.assert_array_equal(m.velocity, np.zeros(3))
        frame(m, s, o, np.zeros(3), .6)
    assert m.active
    assert m.position[0] == pytest.approx(.025)


def test_backlog_is_bounded_and_opposite_updates_cancel():
    m, s, o = rig()
    s.p_GI[1] += .05
    frame(m, s, o, None)
    s.p_GI[1] -= .05
    frame(m, s, o, None)
    np.testing.assert_allclose(m.position, np.zeros(3), atol=1e-12)
    s.p_GI[0] += .3
    frame(m, s, o, None)
    assert np.linalg.norm(m._reference - m.position) == pytest.approx(.1)
    for _ in range(45):
        frame(m, s, o, None)
    assert m.position[0] == pytest.approx(.1025)
    assert s.p_GI[0] == pytest.approx(.3)


def test_long_gap_does_not_extrapolate_endpoint_velocity():
    m, s, o = rig()
    s.v_GI[0] = 1.
    m.update(1_000_000_000, s, None)
    np.testing.assert_array_equal(m.position, np.zeros(3))
    np.testing.assert_array_equal(m.velocity, s.v_GI)


def test_corrected_attitude_used_for_both_camera_center_and_body_origin():
    m, s, o = rig(arm=(.1, 0., .05))
    corrected = Rotation.from_euler('z', 5., degrees=True).as_matrix()
    m.position_anchor = True
    m.attitude_anchor = SimpleNamespace(update=lambda *_: corrected, check_ns=None, reference=None)
    for _ in range(90):
        frame(m, s, o, np.zeros(3), .6)
    np.testing.assert_allclose(m.position, o.arm-corrected @ o.arm, atol=1.e-6)
    np.testing.assert_allclose(m.cameras(s)[-1].p_GC, o.arm, atol=1.e-6)
    np.testing.assert_array_equal(m.velocity, np.zeros(3))
    np.testing.assert_array_equal(s.p_GI, np.zeros(3))
    np.testing.assert_array_equal(m.rotation, corrected)


def test_expiry_alone_does_not_rescale_past_travel():
    m, s, o = rig()
    m.position_anchor = True
    m.attitude_anchor = SimpleNamespace(update=lambda *args: args[-1], check_ns=None, reference=None)
    frame(m, s, o, np.array([.1, 0., 0.]), .6)
    np.testing.assert_allclose(m.position, [.06, 0., 0.])
    # A fit recomputed only from surviving older rows.
    s.augment_with_camera(2, o.ic, o.arm)
    o.step = np.zeros(3)
    m.update(100_000_000, s, SimpleNamespace(depth_m=.4))
    assert m.scale == .4
    np.testing.assert_allclose(m.position, [.06, 0., 0.])
    frame(m, s, o, np.zeros(3), .4)
    assert m.position[0] < .06
    assert m._target_scale == .4


def test_position_match_requires_fresh_consistent_metric_evidence_and_slews():
    m, s, o = rig()
    m.active = True
    m.scale = .6
    m._view_center = np.zeros(3)
    anchor = SimpleNamespace(PERIOD_NS=300_000_000)
    m.attitude_anchor = anchor

    def observe(k, x, depth=.6):
        anchor.check_ns = k*anchor.PERIOD_NS
        anchor.displacement = lambda *_: (np.array([x, 0., 0.]), depth)
        m._align_camera(anchor.check_ns)

    observe(1, .04)
    observe(2, -.04)  # inconsistent
    observe(3, .2)    # outside the local bound
    observe(4, .04)
    observe(6, .04)   # gap
    observe(7, .04, .9)
    observe(8, .04)
    np.testing.assert_array_equal(m._alignment, np.zeros(3))
    observe(9, .04)
    np.testing.assert_allclose(m._alignment, [.0075, 0., 0.])
    np.testing.assert_allclose(m.center, m._reference)
    m._advance_output(np.zeros(3), .05)
    np.testing.assert_allclose(m.position, [.0025, 0., 0.])
    m._prior_deadline = 10**10
    observe(10, .04)
    assert m._previous_match is None
    np.testing.assert_allclose(m._alignment, [.0075, 0., 0.])
    m._prior_deadline = None
    observe(11, .04)
    m.active = False
    observe(12, .04)
    assert m._previous_match is None


def test_ros_stop_keeps_local_path_and_twist_fixed_while_map_moves():
    pytest.importorskip('rclpy')
    from unittest.mock import Mock
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Path
    from openvio_slam.estimator.local_odometry import LocalOdometry
    from openvio_slam.ros.vio_node import OpenVIOSLAMNode

    m, s, o = rig()
    local = LocalOdometry()
    local.update(np.eye(3), np.zeros(3), False)
    frame(m, s, o, np.array([.01, .02, 0.]), .6)
    assert np.linalg.norm(m.velocity) > 0 and np.linalg.norm(m.position) > 0
    local.update(m.rotation, m.position, True)
    node = Mock(_motion=m, _local=local, _msckf=SimpleNamespace(state=s), _path=Path())
    node._pub_map_odom.get_subscription_count.return_value = 1
    OpenVIOSLAMNode._publish_odometry(node, Time(sec=2))
    mapped = node._pub_map_odom.publish.call_args.args[0]
    odom = node._pub_odom.publish.call_args.args[0]
    correction, body = node._tf_broadcaster.sendTransform.call_args.args[0]
    assert correction.header.stamp == body.header.stamp == mapped.header.stamp == odom.header.stamp
    assert (mapped.header.frame_id, odom.header.frame_id) == ('map', 'odom')
    assert node._path.poses[-1].pose == odom.pose.pose
    p, v = odom.pose.pose.position, odom.twist.twist.linear
    np.testing.assert_array_equal([p.x, p.y, p.z, v.x, v.y, v.z], np.zeros(6))
    p = mapped.pose.pose.position
    np.testing.assert_allclose([p.x, p.y, p.z], m.position)
    assert mapped.twist == odom.twist
