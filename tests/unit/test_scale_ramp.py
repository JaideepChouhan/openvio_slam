"""Controlled three-block scale fits with analytic IMU integrals."""
import numpy as np
import pytest

from openvio_slam.estimator.visual_velocity import VisualVelocity, _Block


def simulate(enabled, ramp, cycles=3):
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3), scale_ramp=enabled)
    samples = []
    velocity = np.zeros(3)
    offset = np.array([.1, -.2, 9.81])
    t = 0.
    # Piecewise constant real acceleration. The IMU alone sees an additional
    # offset + ramp*t. Both the endpoint and the mean velocities are exact.
    for dt, ax in [(.70, .11), (.76, 0.), (.74, -.11), (.72, 0.)] * cycles:
        accel = np.array([ax, 0., 0.])
        force = accel + offset + t*ramp
        block = _Block(dt, (velocity + .5*dt*accel)/.6, np.zeros(3),
                       force*dt + ramp*dt**2/2, force*dt/2 + ramp*dt**2/6)
        obs.blocks.append(block)
        samples.append(obs._estimate(round(t*1e9), round((t+dt)*1e9), block))
        velocity += accel*dt
        t += dt
    return obs, samples


def test_unequal_blocks_recover_scale_and_keep_raw_admission():
    ramp = np.array([.04, -.01, .005])
    obs, samples = simulate(True, ramp)
    legacy, baseline = simulate(False, ramp)
    assert len(obs.fit) == len(legacy.fit) >= 5
    assert all(s is None or s.ramp_mps3 is None for s in samples[:6])
    assert samples[-1].raw_depth_m == baseline[-1].depth_m
    assert abs(baseline[-1].depth_m - .6) > .01
    assert samples[-1].depth_m == pytest.approx(.6)
    np.testing.assert_allclose(samples[-1].ramp_mps3, ramp, atol=1e-12)
    np.testing.assert_allclose(samples[-1].body_mps, .6*obs.blocks[-1].flow, atol=1e-12)
    ns = samples[-1].end_ns
    assert obs.prior_deadline_ns(.6, ns) == legacy.prior_deadline_ns(.6, ns)
    assert obs.prior_deadline_ns(.6, ns) is not None
    assert obs._estimate(ns, ns+obs.FIT_NS+1, _Block(.7, *np.zeros((4, 3)))) is None


def test_offset_only_needs_no_ramp_and_history_remains_bounded():
    obs, samples = simulate(True, np.zeros(3), cycles=8)
    assert 5 <= len(obs.fit) <= obs.fit.maxlen == 16
    assert samples[-1].end_ns - obs.fit[0][0] <= obs.FIT_NS
    assert samples[-1].depth_m == pytest.approx(.6)
    assert all(s is None or s.ramp_mps3 is None for s in samples)


def test_unobservable_ramp_does_not_replace_scale():
    # All x are proportional to k. Depth and acceleration drift are inseparable.
    obs = VisualVelocity(np.eye(3), np.zeros(3), np.zeros(3), scale_ramp=True)
    for ns in range(5):
        x, y = np.array([.1, 0., 0.]), np.array([.06, .03, 0.])
        obs.fit.append((ns, x@x, x@y, y@y, .49, x, y))
    assert obs._ramp_fit(np.linalg.norm(y)/.1, 5*(x@x), 5*(x@y), 5*(y@y)) is None
