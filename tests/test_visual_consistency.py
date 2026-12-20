"""Geometry and covariance regressions for the right-error MSCKF."""
from types import SimpleNamespace

import cv2
import numpy as np

from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.frontend.feature_manager import FeatureManager
from openvio_slam.frontend.undistortion import PinholeCameraModel


def make_filter(**overrides):
    cam = PinholeCameraModel(dict(fx=500., fy=750., cx=320., cy=240.,
                                  dist=[.12, -.05, .003, -.002, .01]))
    return MSCKF(dict(pixel_noise=.5, **overrides), cam,
                 dict(R_IC=np.eye(3), p_IC=np.zeros(3)))


def test_rectified_features_use_intrinsics_once():
    camera = make_filter().camera
    mgr = FeatureManager({}, camera)
    image = np.zeros((480, 640), dtype=np.uint8)
    empty = np.empty((0, 2))
    pixels = np.array([[70., 100.], [76., 105.]])
    mgr.process_frame(image, empty, [], pixels[:1], np.zeros((1, 32), dtype=np.uint8), 12)
    _, active = mgr.process_frame(image, pixels[1:], [True], empty, [], 12)
    for (_, xy), uv in zip(active[0].observations, pixels):
        np.testing.assert_allclose(camera.normalized_to_pixel(xy), uv, atol=1e-10)
        # Raw input still needs the lens model.
        raw, _ = cv2.projectPoints(np.r_[xy, 1.], np.zeros(3), np.zeros(3),
                                   camera.K, camera.dist)
        np.testing.assert_allclose(camera.pixel_to_normalized(raw.ravel()), xy, atol=1e-6)


def test_pixel_information_matches_landmark_schur_complement():
    f = make_filter()
    point = np.array([.4, .2, 3.])
    track = SimpleNamespace(observations=[])
    for i in range(5):
        f.state.p_GI[0] = .12 * i
        f.augment_state(i)
        v = point - f.state.p_GI
        track.observations.append((i, v[:2]/v[2]))
    h, residual = f._process_feature(track)
    np.testing.assert_allclose(residual, 0., atol=1e-10)
    # Independently differentiate pixel predictions in the position subspace.
    jac = []
    for cam in f.state.camera_window:
        def project(dp):
            p = point + dp - cam.p_GC
            return f.camera.normalized_to_pixel(p[:2]/p[2])
        step = 1e-5
        jac.append(np.column_stack([(project(d)-project(-d))/(2*step)
                                    for d in np.eye(3)*step]))
    landmark = np.vstack(jac)
    positions = np.zeros((10, 15))
    for i, j in enumerate(jac):
        positions[2*i:2*i+2, 3*i:3*i+3] = -j
    projector = np.eye(10) - landmark @ np.linalg.pinv(landmark)
    expected = positions.T @ projector @ positions / .5**2
    actual = h[:, 15:].reshape(len(h), 5, 6)[:, :, 3:].reshape(len(h), 15)
    np.testing.assert_allclose(actual.T @ actual / f.meas_noise, expected, atol=1e-5)
