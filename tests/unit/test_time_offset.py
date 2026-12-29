import cv2
import numpy as np
import pytest

from tools.estimate_time_offset import estimate, image_rotation, ray_rotation


def turns(offset_ms):
    # Analytic motion so the expected shift is independent of the gyro integrator.
    def angle(t):
        return .32*np.sin(3.2*t) + .09*np.sin(9*t)

    t = np.arange(0., 17., .01)
    rate = .32*3.2*np.cos(3.2*t) + .09*9*np.cos(9*t)
    gyro = rate[:, None] * np.array([0., 0., 1.])
    frames = np.arange(.4, 16.6, 1/15)
    visual = np.diff(angle(frames + offset_ms/1000.)) / np.diff(frames)
    rates = visual[:, None] * np.array([0., -1., 0.])
    return t, gyro, np.column_stack((frames[:-1], frames[1:], rates))


@pytest.mark.parametrize("offset_ms", [-84, 37])
def test_shift_with_unknown_axis_sign_and_imu_dropout(offset_ms):
    t, gyro, pairs = turns(offset_ms)
    valid = abs(t - 3) > .15
    report = estimate(t[valid], gyro[valid], pairs)
    assert report["warnings"] == []
    assert report["R_IC"] is None
    assert report["offset_ms"] == report["validation_peak_ms"] == offset_ms
    assert report["validation"]["fitted"]["rmse_rad_s"] < .002


def test_do_not_calibrate_stationary_or_invalid_data():
    t, gyro, pairs = turns(-32)
    with pytest.raises(ValueError, match="gyro motion"):
        estimate(t, gyro*0, pairs)
    with pytest.raises(ValueError, match="non-increasing"):
        estimate(t[::-1], gyro, pairs)
    pairs[:, 2:] = 0.
    with pytest.raises(ValueError, match="tracked rotation"):
        estimate(t, gyro, pairs)


def test_boundary_and_inconsistent_delay_are_flagged():
    t, gyro, pairs = turns(-84)
    assert "peak at search boundary" in estimate(t, gyro, pairs, 50)["warnings"]
    pairs[len(pairs)//2:] = turns(37)[2][len(pairs)//2:]
    assert any("differ" in w for w in estimate(t, gyro, pairs)["warnings"])


def test_camera_rotation_sign_and_outliers():
    rng = np.random.default_rng(42)
    k = np.array([[510., 0., 320.], [0., 510., 240.], [0., 0., 1.]])
    d = np.zeros(5)
    rotation = np.array([.004, .021, -.007])
    homography = k @ cv2.Rodrigues(rotation)[0].T @ np.linalg.inv(k)
    points = rng.uniform([50, 50], [590, 430], (130, 1, 2))
    warped = cv2.perspectiveTransform(points, homography)
    warped[:15] += [40, -65]
    np.testing.assert_allclose(ray_rotation(points, warped, k, d), rotation, atol=1e-7)
    image = rng.integers(0, 256, size=(480, 640), dtype=np.uint8)
    second = cv2.warpPerspective(image, homography, (640, 480))
    np.testing.assert_allclose(image_rotation(image, second, k, d), rotation, atol=.0005)
    assert image_rotation(image*0, second, k, d) is None


def test_multiaxis_fit_and_independent_scoring():
    t, gyro, pairs = turns(-47)
    # Define a second axis with its own frequency and a known mounting rotation.
    gyro[:, 0] = .75 * np.cos(4*t)
    start, end = pairs[:, :2].T
    second = .75 * (np.sin(4*(end-.047))-np.sin(4*(start-.047))) / (4*(end-start))
    r = cv2.Rodrigues(np.array([.6, -.5, 2.]))[0]
    pairs[:, 2:] = np.column_stack((second, np.zeros(len(second)), -pairs[:, 3])) @ r
    result = estimate(t, gyro, pairs)
    assert result["warnings"] == []
    assert result["offset_ms"] == -47
    np.testing.assert_allclose(result["R_IC"], r, atol=1e-4)
    # Deliberately supply an incorrect reference to detect accidental refitting.
    result["offset_ms"] = 12
    check = estimate(t, gyro, pairs, reference=result)["independent"]
    assert check["fitted"]["rmse_rad_s"] > check["zero"]["rmse_rad_s"]


def test_replay_scores_use_the_same_camera_intervals(tmp_path):
    from tools.rotation_report import compare

    epoch = 1797772900 * 10**9
    t = np.arange(5) * .07
    pairs = np.column_stack((t[:-1], t[1:], np.tile([1., 0., 0.], (4, 1))))
    r = cv2.Rodrigues(np.array([0., 0., np.pi/2]))[0]
    paths = [tmp_path / "all.npz", tmp_path / "missing.npz"]
    for path, kept in zip(paths, [np.arange(5), [0, 1, 3, 4]]):
        states = np.zeros((5, 16))
        states[:, 6] = np.cos(t/2)
        states[:, 8] = np.sin(t/2)
        np.savez(path, image_ns=epoch+np.rint(t[kept]*1e9).astype(np.int64), states=states[kept])
    for score in compare(pairs, epoch, r, paths).values():
        assert score["pairs"] == 2
        assert score["rms_deg"] < 1e-10


def test_legacy_portrait_projection_about_pixel_center():
    from tools.estimate_time_offset import portrait_v7_k

    k = np.array([[500., 0, 319.5], [0., 510., 239.5], [0., 0., 1.]])
    result = portrait_v7_k(k, 640, 480)
    np.testing.assert_allclose(result[:, 2], k[:, 2])
    np.testing.assert_allclose(result.diagonal(), [375., 680., 1.])
