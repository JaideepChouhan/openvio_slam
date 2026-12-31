"""Geometry and covariance regressions for the right-error MSCKF."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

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


def test_static_bias_restarts_on_constant_yaw_and_uses_elapsed_time():
    from openvio_slam.imu.initializer import VIOInitializer
    init = VIOInitializer(dict(static_init_duration=1., static_max_rate=.05))
    stationary = np.array([0., 0., 9.81])
    for _ in range(12):
        init.add_imu_measurement([0., 0., .2], stationary, .1)
    assert not init._static_done
    init.add_imu_measurement([0., 0., .01], stationary, .25)
    init.add_imu_measurement([0., 0., .03], stationary, .75)
    for i in range(10):
        init.add_imu_measurement([0., 0., .04], stationary, .05)
    init.confirm_stationary(True)
    f = make_filter(gyro_noise=.005, gyro_bias_walk=.001)
    f.initialize_from(init.get_initial_state())
    np.testing.assert_allclose(f.state.b_g, [0., 0., .025])
    variance = .005**2 + .001**2 * (1/3 + .5)
    np.testing.assert_allclose(f.state.P[9:12, 9:12], variance * np.eye(3))


def test_static_bias_variance_matches_white_noise_and_bias_walk():
    rng = np.random.default_rng(324)
    dt, samples, age = .01, 300, .7
    f = make_filter(gyro_noise=.005, gyro_bias_walk=.003)
    f.initialize_from(dict(q_GI=np.array([1., 0., 0., 0.]), gyro_average_s=samples*dt,
                           gyro_average_age_s=age))
    # Independent draws of end bias minus noisy, time-averaged gyro at rest.
    walk = np.cumsum(rng.normal(0., f.sigma_bg*np.sqrt(dt), (5000, samples)), axis=1)
    end = walk[:, -1] + rng.normal(0., f.sigma_bg*np.sqrt(age), len(walk))
    mean = (walk + rng.normal(0., f.sigma_g/np.sqrt(dt), walk.shape)).mean(axis=1)
    np.testing.assert_allclose(np.var(end-mean), f.state.P[9, 9], rtol=.06)


def test_joint_gate_rejects_incompatible_tracks_before_mutation():
    f = make_filter()
    h = np.zeros((2, f.state.state_dim))
    h[:, 3] = 1000.
    r = np.array([3., -3.])
    # Each pixel alone is compatible with uncertainty in the same position.
    individual = r**2 / np.diag(h @ f.state.P @ h.T + np.eye(2)*f.meas_noise)
    assert np.max(individual) < 1.
    prior = f.state.P.copy()
    assert not f._visual_update(h, r)
    np.testing.assert_array_equal(prior, f.state.P)
    np.testing.assert_array_equal(f.state.p_GI, np.zeros(3))


def test_gate_keeps_qr_tail_and_original_degrees_of_freedom():
    rng = np.random.default_rng(209)
    f = make_filter()
    n = f.state.state_dim
    q, _ = np.linalg.qr(rng.normal(size=(70, n+1)))
    h = q[:, :n]
    # The final direction is entirely outside the column space of H.
    # A reduced-only NIS would be zero for both residuals.
    assert not f._visual_update(h, q[:, n]*np.sqrt(f.meas_noise * 120))
    assert f._visual_update(h, q[:, n]*np.sqrt(f.meas_noise * 65))


def test_compressed_update_agrees_with_full_measurement_update():
    rng = np.random.default_rng(817)
    fast, dense = make_filter(), make_filter()
    for filt in [fast, dense]:
        for k in range(4):
            filt.augment_state(k)
    h = rng.normal(size=(120, fast.state.state_dim))
    r = rng.normal(scale=.35, size=len(h))
    assert fast._visual_update(h, r)
    dense._kalman_update(h, r, dense.meas_noise * np.eye(len(r)))
    for key in ('q_GI', 'v_GI', 'p_GI', 'b_g', 'b_a', 'P'):
        np.testing.assert_allclose(getattr(fast.state, key), getattr(dense.state, key), atol=1e-12)


def test_configured_confidence_changes_joint_gate():
    h = np.zeros((1, 15))
    r = np.array([.5])
    assert make_filter(chi2_threshold=.95)._visual_update(h, r)
    assert not make_filter(chi2_threshold=.50)._visual_update(h, r)


def test_injection_transports_full_posterior_to_new_tangent_spaces():
    from openvio_slam.utils.so3 import log_map, exp_map
    f = make_filter()
    s = f.state
    for k in range(3):
        f.augment_state(k)
    rng = np.random.default_rng(231)
    a = rng.normal(size=(s.state_dim, s.state_dim))
    posterior = a @ a.T
    delta = rng.normal(scale=.12, size=s.state_dim)
    transform = np.eye(s.state_dim)
    eps = 1e-5
    for offset in (0, 15, 21, 27):
        sl = slice(offset, offset+3)
        d = delta[sl]

        def reset(e):
            return log_map(exp_map(d).T @ exp_map(d+e))

        transform[sl, sl] = np.column_stack(
            [(reset(e)-reset(-e))/(2*eps) for e in eps*np.eye(3)])
    expected = transform @ posterior @ transform.T
    s.inject_correction(delta, posterior)
    np.testing.assert_allclose(s.P, expected, atol=1e-8, rtol=0.)
    assert np.linalg.eigvalsh(s.P).min() > -1e-10


@pytest.mark.parametrize("endpoint", [False, True])
def test_discrete_imu_step_against_all_fifteen_numerical_derivatives(endpoint):
    from copy import deepcopy
    from openvio_slam.utils.so3 import log_map
    from openvio_slam.utils.quaternion import quat_exp
    f = make_filter(force_at_endpoint=endpoint)
    f.state.q_GI = quat_exp(np.array([.31, -.11, .54]))
    f.state.v_GI = np.array([.2, .4, .3])
    args = (np.array([.8, -.9, 1.2]), np.array([1., .2, 9.1]), .032)
    ref = deepcopy(f)
    ref.propagate(*args)
    a = ref.state

    def error(delta):
        test = deepcopy(f)
        test.state.apply_error_state(delta)
        test.propagate(*args)
        b = test.state
        return np.r_[log_map(a.R_GI.T @ b.R_GI), b.p_GI-a.p_GI, b.v_GI-a.v_GI,
                     b.b_g-a.b_g, b.b_a-a.b_a]

    eps = 1e-5
    numeric = np.column_stack([(error(d)-error(-d))/(2*eps) for d in eps*np.eye(15)])
    np.testing.assert_allclose(ref._transition, numeric, atol=2e-9, rtol=0.)


def test_integrated_acceleration_noise_position_velocity_cross_block():
    f = make_filter(accel_noise=.1)
    f.state.P.fill(0.)
    dt = .02
    f.propagate(np.zeros(3), np.array([0., 0., 9.81]), dt)
    expected = np.kron(np.array([[dt**3/3, dt**2/2], [dt**2/2, dt]]), np.eye(3)*.1**2)
    np.testing.assert_allclose(f.state.P[3:9, 3:9], expected, atol=1e-12)


def test_batched_reset_matches_scalar_jacobians():
    from openvio_slam.utils.so3 import right_jacobian, right_jacobians
    rng = np.random.default_rng(23)
    errors = np.vstack([np.zeros(3), [1e-9, 0., 0.], rng.normal(0, .15, (13, 3))])
    expected = np.stack([right_jacobian(d) for d in errors])
    np.testing.assert_allclose(right_jacobians(errors), expected, atol=1e-13, rtol=0.)


def test_projected_track_is_invariant_to_global_translation_and_yaw():
    from openvio_slam.utils.quaternion import quat_exp
    f = make_filter()
    track = SimpleNamespace(observations=[])
    point = np.array([.2, -.1, 3.])
    for i in range(5):
        f.state.q_GI = quat_exp(np.array([.01*i, .05*i, -.03*i]))
        f.state.p_GI = np.array([.12*i, .02*i, .03])
        f.augment_state(i)
        cam = f.state.camera_window[-1]
        v = cam.R_GC.T @ (point - cam.p_GC)
        track.observations.append((i, v[:2] / v[2]))
    h, _ = f._process_feature(track)
    gauge = np.zeros((f.state.state_dim, 4))
    up = np.array([0., 0., 1.])
    for i, cam in enumerate(f.state.camera_window):
        j = 15 + 6*i
        gauge[j:j+3, 3] = cam.R_GC.T @ up
        gauge[j+3:j+6, 3] = np.cross(up, cam.p_GC)
        gauge[j+3:j+6, :3] = np.eye(3)
    np.testing.assert_allclose(h @ gauge, 0., atol=1e-10)


def test_static_gravity_posterior_matches_simulated_tilt_and_bias():
    from openvio_slam.utils.so3 import hat
    # Brownian bias sampled at midpoints plus independent white noise.
    rng = np.random.default_rng(45)
    n = np.array([2., -1., 2.]) / 3
    samples, t, age, sigma, walk = 50000, 3., .5, .085, .012
    f = make_filter(accel_noise=sigma, accel_bias_walk=walk)
    prior = f.state.P[12, 12]
    b = rng.normal(size=(samples, 3)) * np.sqrt(prior)
    average = np.zeros_like(b)
    for _ in range(60):
        step = rng.normal(size=b.shape) * (walk * np.sqrt(t / 60))
        average += (b + step * .5) / 60
        b += step
    b += rng.normal(size=b.shape) * (walk * np.sqrt(age))
    average += rng.normal(size=b.shape) * (sigma / np.sqrt(t))
    innovation = average @ n
    gain = np.mean(b * innovation[:, None], axis=0) / np.mean(innovation**2)
    db = b - innovation[:, None] * gain
    theta = np.cross(n, average) / 9.81
    f._condition_on_gravity(n * 9.96, t, age)
    p = f.state.P
    np.testing.assert_allclose(f.state.b_a, gain * .15, atol=.002)
    simulated = np.cov(np.c_[theta, db].T)
    tangent = -hat(n) @ hat(n)
    block = np.block([[tangent @ p[:3, :3] @ tangent, p[:3, 12:15]],
                      [p[12:15, :3], p[12:15, 12:15]]])
    scale = np.sqrt(np.diag(simulated))
    assert np.max(np.abs((block - simulated) / np.outer(scale, scale))) < .03
    assert np.linalg.eigvalsh(p).min() > 0


def test_coherent_attitude_outlier_in_large_batch_uses_rank_one_limit():
    """A single outlying direction can pass the full, high-DOF gate."""
    from scipy.stats import chi2
    from openvio_slam.utils.so3 import log_map

    f = make_filter()
    control = make_filter(attitude_confidence=1.)
    n = f.state.state_dim
    h = np.zeros((100, n))
    h[0, 2] = 100.
    h[1, 3] = 100.
    p = f.state.P.copy()
    r = np.zeros(100)
    variance = p[2, 2]*100**2 + f.meas_noise
    r[0] = 5*np.sqrt(variance)
    r[1] = .25
    assert control._visual_update(h, r)
    assert f._visual_update(h, r)
    assert f.limited_batches == 1 and control.limited_batches == 0
    # Only yaw is observable in this six-row projection.
    weight = np.sqrt(chi2.ppf(.99, 1)) / 5
    np.testing.assert_allclose(log_map(f.state.R_GI),
                               weight*log_map(control.state.R_GI), atol=1e-12)
    np.testing.assert_allclose(f.state.p_GI, control.state.p_GI, atol=1e-12)
    gain = weight*p[2, 2]*100/variance
    expected = (1-100*gain)**2*p[2, 2]+gain**2*f.meas_noise
    np.testing.assert_allclose(f.state.P[2, 2], expected, atol=1e-12)
    assert f.state.P[2, 2] > control.state.P[2, 2]
    assert np.linalg.eigvalsh(f.state.P).min() > 0.


def test_directional_gain_matches_whitened_projection_with_cross_covariance():
    from scipy.stats import chi2
    from openvio_slam.estimator.msckf import _attitude_gain

    rng = np.random.default_rng(49)
    a = rng.normal(size=(24, 24))
    p = a @ a.T + np.eye(24)
    h = rng.normal(size=(12, 24))
    cross = p @ h.T
    s = h @ cross + np.eye(12)
    lower = np.linalg.cholesky(s)
    k = np.linalg.solve(s, cross.T).T
    z = rng.normal(size=12)*8
    r = lower @ z
    # Use the right singular vectors of the whitened gain independently.
    indices = np.r_[0:3, 9:12]
    basis = np.linalg.svd(k[indices] @ lower, full_matrices=False)[2]
    direction = basis.T @ (basis @ z)
    length = np.linalg.norm(direction)
    radius = np.sqrt(chi2.ppf(.99, 6))
    assert length > radius
    direction /= length
    shrink = np.eye(12) - (1-radius/length)*np.outer(direction, direction)
    robust = _attitude_gain(k, cross, r, .99)
    np.testing.assert_allclose(robust @ lower, k @ lower @ shrink, atol=1e-11)
    np.testing.assert_allclose(robust[indices] @ r, k[indices] @ r * radius/length, atol=1e-11)
    assert _attitude_gain(k, cross, r*.001, .99) is k


def test_zero_information_and_invalid_attitude_confidence():
    import pytest
    for confidence in (0., 1.2, np.nan):
        with pytest.raises(ValueError, match='attitude_confidence'):
            make_filter(attitude_confidence=confidence)
    f = make_filter()
    p = f.state.P.copy()
    assert f._visual_update(np.zeros((5, len(p))), np.zeros(5))
    assert f.limited_batches == 0
    np.testing.assert_array_equal(p, f.state.P)


def test_placeholder_keeps_legacy_gain_without_guessing_from_rotation():
    reference = make_filter()
    # Identity can be a real mount. Only explicit placeholder metadata
    # should override the configured limiter.
    assert reference.attitude_confidence == .99
    f = MSCKF(dict(attitude_confidence=.99), reference.camera,
              dict(R_IC=np.eye(3), p_IC=np.zeros(3), placeholder=True))
    assert f.attitude_confidence == 1.


def test_static_rate_density_only_controls_the_initial_gyro_average():
    nominal = make_filter(gyro_noise=.005, gyro_bias_walk=2e-5)
    measured = make_filter(gyro_noise=.005, static_gyro_noise=.00015,
                           gyro_bias_walk=2e-5)
    for f in (nominal, measured):
        f.initialize_from(dict(q_GI=np.array([1., 0., 0., 0.]), gyro_average_s=3.,
                               gyro_average_age_s=.5))
    expected = .00015**2 / 3 + (1. + .5) * (2e-5)**2
    np.testing.assert_allclose(measured.state.P[9:12, 9:12], np.eye(3) * expected)
    assert nominal.state.P[9, 9] > 1000 * expected
    np.testing.assert_array_equal(measured._noise_rate, nominal._noise_rate)
    measured.propagate(np.zeros(3), np.array([0., 0., 9.81]), .01)
    assert measured.state.P[9, 9] == pytest.approx(expected + (2e-5)**2 * .01, abs=1e-17)


@pytest.mark.parametrize("bad", [True, None, 0., -.1, float("nan"), float("inf")])
def test_invalid_stationary_density(bad):
    with pytest.raises(ValueError, match='static_gyro_noise'):
        make_filter(static_gyro_noise=bad)


def test_grouped_tracks_preserve_gates_order_and_joint_update(monkeypatch):
    from copy import deepcopy
    from openvio_slam.utils.quaternion import quat_exp
    f = make_filter(window_size=12)
    for i in range(8):
        f.state.p_GI = np.array([.08*i, .005*i*i, .01*i])
        f.state.q_GI = quat_exp(np.array([.01*i, -.004*i, .02*i]))
        f.augment_state(10+i)

    def track(point, cameras):
        obs = [(0, np.zeros(2))]  # older than the clone window
        for cam in cameras:
            v = cam.R_GC.T @ (point-cam.p_GC)
            obs.append((cam.frame_id, v[:2]/v[2]))
        obs[-1][1][0] += .0001
        return SimpleNamespace(observations=obs)

    cams = f.state.camera_window
    tracks = [track(np.array([.01*i, -.12, 2.+i*.03]), cams if i % 4 else cams[2:])
              for i in range(43)]
    tracks[2] = track(np.array([.3, .1, -2.]), cams)  # behind the camera
    tracks[7] = track(np.array([.3, .1, 200.]), cams)  # insufficient parallax
    tracks[11] = track(np.array([.3, .1, 2.]), cams[:2])
    tracks[13].observations[3][1][1] += .2  # poor reprojection
    reference = [f._process_feature(x) for x in tracks]
    assert [i for i, v in enumerate(reference) if v is None] == [2, 7, 11, 13]
    original = f.triangulator.triangulate_tracks
    calls = []

    def record(rotations, centers, xy):
        calls.append(len(xy))
        return original(rotations, centers, xy)

    monkeypatch.setattr(f.triangulator, 'triangulate_tracks', record)
    together = f._process_features(tracks)
    assert max(calls) == 16 and sum(calls) == len(tracks) - 1
    for actual, expected in zip(together, reference):
        if expected is None:
            assert actual is None
        else:
            for a, b in zip(actual, expected):
                np.testing.assert_allclose(a, b, atol=1e-10, rtol=1e-10)
    def fail_batch(rotations, centers, xy):
        if len(xy) > 1:
            raise np.linalg.LinAlgError('failed batched factorization')
        return original(rotations, centers, xy)

    with monkeypatch.context() as patch:
        patch.setattr(f.triangulator, 'triangulate_tracks', fail_batch)
        recovered = f._process_features(tracks)
    assert [v is None for v in recovered] == [v is None for v in reference]

    single = deepcopy(f)
    monkeypatch.setattr(single, '_process_features', lambda _: reference)
    single.update_with_features(tracks)
    f.update_with_features(tracks)
    assert f.fused_tracks == single.fused_tracks > 0
    np.testing.assert_allclose(f.state.P, single.state.P, atol=1e-12)
    np.testing.assert_allclose(f.state.p_GI, single.state.p_GI, atol=1e-12)


def test_compiled_remap_preserves_pixels_and_reduces_storage():
    cam = make_filter().camera
    image = np.random.default_rng(59).integers(0, 256, (480, 640), dtype=np.uint8)
    x, y = cv2.initUndistortRectifyMap(cam.K, cam.dist, None, cam.K,
                                       (cam.width, cam.height), cv2.CV_32FC1)
    expected = cv2.remap(image, x, y, cv2.INTER_LINEAR)
    np.testing.assert_array_equal(cam.undistort_image(image), expected)
    assert cam._map1.nbytes + cam._map2.nbytes == 6 * image.size


def test_shared_imu_rotation_terms_match_independent_maps():
    from openvio_slam.utils.so3 import exp_map, increment_and_jacobian, right_jacobian
    for scale in (0., 1e-9, 1e-7, 1e-4, .01, .5, 3.14):
        v = scale*np.array([.4, -.8, .9])
        inc, jac = increment_and_jacobian(v)
        np.testing.assert_allclose(inc, exp_map(v), rtol=0., atol=1e-15)
        np.testing.assert_allclose(jac, right_jacobian(v), rtol=0., atol=1e-15)


@pytest.mark.parametrize('count', [0, 1, 12])
def test_joint_rotation_correction_matches_independent_hamilton_products(count):
    from openvio_slam.utils.quaternion import quat_exp, quat_multiply, quat_normalize

    f = make_filter(window_size=12)
    rng = np.random.default_rng(93)
    for frame in range(count):
        f.state.q_GI = quat_exp(rng.normal(size=3))
        f.augment_state(frame)
    s = f.state
    original = [s.q_GI] + [cam.q_GC for cam in s.camera_window]
    delta = rng.normal(scale=.015, size=s.state_dim)
    delta[:3] *= 1e-7  # small-angle IMU and ordinary clone increments
    offsets = [0] + [15+6*i for i in range(count)]
    expected = [quat_normalize(quat_multiply(q, quat_exp(delta[j:j+3])))
                for q, j in zip(original, offsets)]
    s.inject_correction(delta, s.P.copy())
    actual = [s.q_GI] + [cam.q_GC for cam in s.camera_window]
    np.testing.assert_allclose(actual, expected, rtol=0., atol=1e-15)
