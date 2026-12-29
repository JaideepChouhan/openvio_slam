import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.calibrate_rig import (board_points, calibrate, gyro_path, hand_eye,
                                 intrinsics, review, solve_lever)


def trajectory(frequency=1., noise=0., single=False):
    p = np.array([.082, -.026, .049])
    ic = Rotation.from_euler("xyz", [1.35, .28, -1.8])
    t = np.arange(0., 22., .01)
    v = np.arange(.3, 21.8, 1/15)
    shift = -.046
    omega = frequency*np.array([1.7, 2.3, 3.1])
    bias = np.array([.07, -.04, .12])
    gravity = np.array([0., 9.81, 0.])

    def angles(t):
        return np.maximum(t[:, None]-3., 0)*omega

    def wi(t):
        amp = [.14, 0., 0.] if single else [.14, .12, .17]
        return Rotation.from_euler("xyz", (1-np.cos(angles(t)))*amp)*ic.inv()

    eps = 1.e-5
    gyro = (wi(t-eps).inv()*wi(t+eps)).as_rotvec()/(2*eps) + [.003, -.001, .004]
    amp = np.array([.04, .03, .025])
    acc = amp*np.cos(angles(t))*omega**2*(t[:, None] > 3.)
    accel = wi(t).inv().apply(acc-gravity)+bias
    times = v+shift
    wc = wi(times)*ic
    pc = (np.array([0, 0, -.65])-ic.inv().apply(p)
          + amp*(1-np.cos(angles(times))) + wi(times).apply(p))
    k = np.array([[512., 0., 321.], [0., 511., 239.], [0., 0., 1.]])
    d = np.array([.05, -.1, .001, -.002, 0.])
    obj = board_points(8, 6, 25.)
    points = np.array([cv2.projectPoints(obj, r.as_rotvec(), -r.apply(x), k, d)[0][:, 0]
                       for r, x in zip(wc.inv(), pc)])
    points += np.random.default_rng(13).normal(0, noise, points.shape)
    return (dict(t=t, v=v, points=points, obj=obj, imu=np.column_stack((gyro, accel)),
                 size=np.array([640, 480]), frames=len(v), square_mm=25.,
                 k=k, d=d, source=str(frequency)), ic, p, shift)


def test_metric_extrinsic_and_independent_transfer():
    data, ic, p, shift = trajectory(noise=.025)
    repeat = trajectory(.88, noise=.025)[0]
    first = calibrate(data, data['k'], data['d'])
    assert abs(first['offset_ms']-1000*shift) < 2.
    assert (ic.inv()*Rotation.from_matrix(first['R_IC'])).magnitude() < .01
    np.testing.assert_allclose(first['translation']['p_IC'], p, atol=.004)
    second = calibrate(repeat, data['k'], data['d'], first)
    assert review(first, second) == []
    second['held_out']['position_difference_m'] = .1
    assert review(first, second)
    k, _ = intrinsics(data)
    np.testing.assert_allclose(k, data['k'], atol=2.)


def test_reject_one_axis_and_imu_gaps():
    data, _, _, _ = trajectory(single=True)
    with pytest.raises(ValueError, match="one axis"):
        calibrate(data, data['k'], data['d'])
    data['t'][400:] += .2
    with pytest.raises(ValueError, match="gap"):
        gyro_path(data['t'], data['imu'])
    with pytest.raises(ValueError, match="underconstrained"):
        solve_lever(np.zeros((90, 9)), np.zeros(90))


def test_board_corner_order_and_metric_units():
    from tools.calibrate_rig import corners
    texture = np.full((480, 640), 255, np.uint8)
    for y in range(7):
        for x in range(9):
            if (x+y) % 2 == 0:
                texture[100+40*y:140+40*y, 140+40*x:180+40*x] = 0
    points = corners(texture, (8, 6), np.array([1., 0.]))
    assert points.shape == (48, 2)
    assert points[7, 0] > points[0, 0]
    other = corners(texture, (8, 6), np.array([-1., 0.]))
    np.testing.assert_allclose(points, other[::-1])
    obj = board_points(8, 6, 23)
    np.testing.assert_allclose(obj[-1]-obj[0], [.161, .115, 0.])
    with pytest.raises(ValueError):
        board_points(8, 6, -23)


def test_exported_profile_matches_tf_and_rejects_reflection(tmp_path, monkeypatch, capsys):
    import sys
    import yaml
    from tools.calibrate_rig import main
    from openvio_slam.utils.rig import launch_parameters, load_rig
    for f, name in [(1., "first"), (.88, "second")]:
        np.savez(tmp_path/f"{name}.npz", **trajectory(f, noise=.025)[0])
    candidate = tmp_path/"rig.yaml"
    monkeypatch.setattr(sys, "argv", ["calibrate_rig", "fit", str(tmp_path/"first.npz"),
                        str(tmp_path/"second.npz"), "--report", str(tmp_path/"report.json"),
                        "--candidate", str(candidate)])
    main()
    capsys.readouterr()
    r, p, ms, k, d = load_rig(candidate)
    params = launch_parameters(candidate)
    angles = [float(params["cam_"+key]) for key in ("roll", "pitch", "yaw")]
    np.testing.assert_allclose(Rotation.from_euler("xyz", angles).as_matrix(), r)
    np.testing.assert_allclose([float(params["cam_"+key]) for key in "xyz"], p)
    assert float(params["camera_time_offset_ms"]) == ms
    assert float(params["fx"]) == k[0, 0]
    np.testing.assert_allclose(yaml.safe_load(params["rig_dist"]), d)
    config = yaml.safe_load(candidate.read_text())
    config["extrinsic"]["R_IC"] = np.diag([-1., 1., 1.]).tolist()
    candidate.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="proper rotation"):
        load_rig(candidate)
