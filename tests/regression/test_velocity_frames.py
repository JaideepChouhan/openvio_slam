from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


def test_both_odometry_publishers_rotate_velocity_into_base_link():
    pytest.importorskip('rclpy')
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Path
    from openvio_slam.ros.vio_node import OpenVIOSLAMNode
    from openvio_slam.ros.publishers import OdometryPublisher
    from openvio_slam.estimator.state import VIOState

    s = VIOState()
    s.q_GI = np.array([1., 0., 0., 1.])/np.sqrt(2)
    s.v_GI = np.array([0., 2., -.3])
    s.p_GI = np.array([.2, .6, 1.])
    node = Mock(_motion=None, _msckf=SimpleNamespace(state=s), _path=Path(), _max_path_len=500)
    node._pub_path.get_subscription_count.return_value = 0
    OpenVIOSLAMNode._publish_odometry(node, Time())
    OdometryPublisher.publish(node, Time(), s.q_GI, s.p_GI, s.v_GI, s.P)
    for pub in (node._pub_odom, node._pub):
        msg = pub.publish.call_args.args[0]
        assert (msg.header.frame_id, msg.child_frame_id) == ('odom', 'base_link')
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        np.testing.assert_allclose([p.x, p.y, p.z], [.2, .6, 1.])
        np.testing.assert_allclose([v.x, v.y, v.z], [2., 0., -.3], atol=1e-12)
    np.testing.assert_array_equal(s.v_GI, [0., 2., -.3])
