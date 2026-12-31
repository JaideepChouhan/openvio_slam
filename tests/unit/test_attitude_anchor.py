import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from openvio_slam.estimator.attitude_anchor import AttitudeAnchor


K = np.array([[510., 0., 320.], [0., 520., 240.], [0., 0., 1.]])
IC = Rotation.from_euler('xyz', [85, -4, 90], degrees=True).as_matrix()
GRAY = np.zeros((480, 640), np.uint8)


def test_frontal_plane_separates_translation_rotation_and_outliers():
    anchor = AttitudeAnchor(K, IC)
    r = Rotation.from_rotvec([.02, .03, -.04]).as_matrix()
    h = r.copy()
    h[:, 2] += [.05, -.04, .08]
    p = np.mgrid[45:280:30, 40:210:30].reshape(2, -1).T.astype(np.float32)
    q = cv2.perspectiveTransform(p[:, None], anchor.K @ h @ anchor.inverse)[:, 0]
    q[::5] += [20., -35.]
    np.testing.assert_allclose(anchor._rotation(p, q), r, atol=1.e-6)
    assert anchor._rotation(p[:10], q[:10]) is None
    assert anchor._rotation(p, p + [60., 0.]) is None
    assert anchor._rotation(p, (p-160.) * [1.12, 1.] + 160.) is None
    strip = p * [1., .05]
    assert anchor._rotation(strip, strip) is None


def test_blank_frames_do_not_anchor_or_repeat_work_between_checks():
    anchor = AttitudeAnchor(K, IC)
    for t in range(10):
        np.testing.assert_array_equal(anchor.update(t*66_000_000, GRAY, IC), IC)
    assert anchor.reference is None
    assert anchor.check_ns == 330_000_000


def test_view_revisit_corrects_filter_drift_in_world_without_moving_reference():
    anchor = AttitudeAnchor(K, IC)
    reference = Rotation.from_euler('zy', [30., 12.], degrees=True).as_matrix()
    gray = np.random.default_rng(14).integers(0, 256, GRAY.shape, dtype=np.uint8)
    anchor.update(0, gray, reference)
    assert anchor.reference.shape == (240, 320)
    error = np.array([.04, .03, -.06])
    error -= (error @ anchor.transverse)*anchor.transverse
    drift = Rotation.from_rotvec(error).as_matrix() @ reference
    for k in range(1, 151):
        corrected = anchor.update(k*66_666_667, gray, drift)
        if k < 10:  # need two observations after acquiring the reference
            np.testing.assert_allclose(corrected, drift)
    np.testing.assert_allclose(corrected, reference, atol=1.e-4)
    np.testing.assert_allclose(anchor.reference_GC, reference @ IC)


def test_mount_direction_slew_limit_rejection_and_camera_gap(monkeypatch):
    anchor = AttitudeAnchor(K, IC)
    image = np.random.default_rng(7).integers(0, 256, GRAY.shape, dtype=np.uint8)
    r = Rotation.from_rotvec([0., .12, 0.]).as_matrix()
    anchor.update(0, image, np.eye(3))
    monkeypatch.setattr(anchor, '_match', lambda _: r)
    obs = anchor._observe(anchor.reference, np.eye(3))
    np.testing.assert_allclose(Rotation.from_rotvec(obs).as_matrix(), IC @ r.T @ IC.T)
    for k in range(1, 11):
        anchor.update(k*65_000_000, image, np.eye(3))
    assert np.isclose(np.linalg.norm(anchor.offset), np.deg2rad(3.)*.065)
    offset = anchor.offset.copy()
    physical = Rotation.from_rotvec([0., .1, .02]).as_matrix()
    out = anchor.update(1_400_000_000, image, physical)
    np.testing.assert_allclose(out, Rotation.from_rotvec(offset).as_matrix() @ physical)
    monkeypatch.setattr(anchor, '_match', lambda _: None)
    anchor.update(1_800_000_000, image, physical)
    assert anchor.previous is None
    np.testing.assert_array_equal(anchor.offset, offset)


def test_apparent_pitch_does_not_override_gravity(monkeypatch):
    anchor = AttitudeAnchor(K, IC)
    gray = np.random.default_rng(22).integers(0, 256, GRAY.shape, dtype=np.uint8)
    anchor.update(0, gray, np.eye(3))
    pitch = .1 * anchor.transverse
    monkeypatch.setattr(anchor, '_observe', lambda *_: pitch)
    for k in range(1, 16):
        np.testing.assert_allclose(anchor.update(k*66_666_667, gray, np.eye(3)),
                                   np.eye(3), atol=1.e-12)
