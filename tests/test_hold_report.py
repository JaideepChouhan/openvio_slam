import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.hold_report import hold


def test_rotating_body_y_into_world_z_and_separating_output_from_filter():
    ns = 10**18 + np.arange(201)*10_000_000
    gyro = np.tile([0., .01, 0.], (201, 1))
    x = np.zeros((21, 16))
    tilt = Rotation.from_euler('x', np.pi/2)
    x[:, [7, 8, 9, 6]] = (Rotation.from_euler('z', -.002*np.arange(21))*tilt).as_quat()
    x[:, 11] = .03
    live = np.zeros((21, 10))
    live[:, 6] = 1.
    data = dict(image_ns=ns[::10]+100_000_000, states=live, filter_states=x)
    result = hold(ns, gyro, data, -100_000_000, 2.)
    assert result['filter_world_z_dps'] == pytest.approx(np.degrees(-.02))
    assert result['residual_world_z_dps'] == pytest.approx(np.degrees(-.02))
    assert result['output_world_z_dps'] == 0.
    del data['filter_states']
    assert 'bias_mean_dps' not in hold(ns, gyro, data, -100_000_000, 2.)
    with pytest.raises(ValueError, match='IMU coverage'):
        hold(ns, gyro, data, 0, 2.)
    with pytest.raises(ValueError, match='IMU coverage'):
        hold(np.delete(ns, np.s_[20:40]), np.delete(gyro, np.s_[20:40], axis=0),
             data, -100_000_000, 2.)
    with pytest.raises(ValueError, match='pose coverage'):
        hold(ns, gyro, data, -100_000_000, 3.)
