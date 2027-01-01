"""Causal mean IMU velocity from existing rectified tracks and specific force.

Experimental independent observer. Assumes a dominant locally front-facing
surface over the fit interval. Never use as an independent MSCKF observation.
"""
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np


def translation(previous, current, rotation, *, min_tracks=10):
    """Return camera displacement / depth in the previous camera frame."""
    if len(previous) < min_tracks:
        return None
    q = current @ rotation[:, :2].T + rotation[:, 2]
    if np.any(q[:, 2] <= 0.1) or not np.isfinite(q).all() or not np.isfinite(previous).all():
        return None
    q = q[:, :2] / q[:, 2, None]
    diff = previous - q

    def solve(points, delta):
        center = points.mean(0)
        c = points - center
        spread = np.sum(c*c)
        if spread < len(c)*.03**2:
            return None
        # delta = d_xy - points * d_z
        dz = -np.sum(c*delta) / spread
        dx, dy = delta.mean(0) + center*dz
        return np.array([dx, dy, dz])

    d = solve(q, diff)
    if d is None:
        return None
    residual = np.linalg.norm(diff - d[:2] + q*d[2], axis=1)
    good = residual < min(.008, max(.0015, 2.5*np.median(residual)))
    if good.sum() < max(min_tracks, .6*len(q)):
        return None
    return solve(q[good], diff[good])


@dataclass
class Sample:
    start_ns: int
    end_ns: int
    body_mps: np.ndarray
    depth_m: float
    coherence: float
    # Optional audit information for the local acceleration-ramp fit.
    raw_depth_m: float | None = None
    ramp_mps3: np.ndarray | None = None


@dataclass
class _Block:
    dt: float
    flow: np.ndarray
    lever: np.ndarray
    dv: np.ndarray
    mean_dv: np.ndarray


class VisualVelocity:
    """Accumulate disjoint blocks. All times are IMU times."""

    FIT_NS = 15_000_000_000
    PAIR_NS = 120_000_000
    MAX_PAIR_NS = 300_000_000

    def __init__(self, R_IC, p_IC, gyro_bias, *, block_s=.7, calibration=None, startup_s=None,
                 scale_ramp=False):
        if not .25 <= block_s <= 2.:
            raise ValueError("Expected block duration between 0.25 and 2 s")
        self.block_ns = round(block_s*1e9)
        if startup_s is not None and not .25 <= startup_s <= block_s:
            raise ValueError("Expected startup duration between 0.25 s and block duration")
        self.startup_ns = round(startup_s*1e9) if startup_s else self.block_ns
        self.calibration = calibration
        self.scale_ramp = scale_ramp
        self.ic = R_IC
        self.arm = p_IC
        self.bias = gyro_bias.copy()
        self.R = np.eye(3)
        self.last_R = self.R
        self.has_scale = False
        self._validated_scale = None
        self.step = self.lever_step = None
        self.last_ns = None
        self.relative_depth = 1.
        self.blocks = deque(maxlen=3)
        self.fit = deque(maxlen=16)
        self.omega = self.force = None
        self.conflicts = 0
        self._begin(None)

    def _begin(self, ns):
        self.start_ns = ns
        self.start_R = self.R
        self.dp = np.zeros(3)
        self.dv = np.zeros(3)
        self.disp = np.zeros(3)
        self.elapsed = 0.

    def integrate(self, gyro, accel, dt):
        w = gyro - self.bias
        mid = w if self.omega is None else .5*(self.omega+w)
        self.R = self.R @ cv2.Rodrigues(mid*dt)[0]
        if self.calibration is not None:
            accel = accel.copy()
            self.calibration.apply_in_place(accel)
        f = self.R @ accel
        a = f if self.force is None else .5*(self.force+f)
        self.dp += (self.dv + .5*a*dt)*dt
        self.dv += a*dt
        self.omega, self.force = w, f
        self.elapsed += dt

    def observe(self, ns, previous, current):
        """Consume every frame, including empty pairs, in normalized coordinates."""
        last, self.last_ns = self.last_ns, ns
        old, self.last_R = self.last_R, self.R
        self.step = self.lever_step = None
        d = None
        # IMU timeline restarts on physical gaps. Additionally require the
        # integrated interval to end exactly at this image, including splits.
        covered = (last is not None and 0 < ns-last <= self.MAX_PAIR_NS
                   and abs(self.elapsed-(ns-self.start_ns)*1e-9) < 1e-6)
        if covered:
            # Slower frame pairs must have stronger visual support.
            d = translation(previous, current, (old @ self.ic).T @ self.R @ self.ic,
                            min_tracks=20 if ns-last > self.PAIR_NS else 10)
        if d is None:
            self._validated_scale = None
            if not covered or ns-last > self.PAIR_NS:
                self.fit.clear()
                self.conflicts = 0
                self.relative_depth = 1.
            self.blocks.clear()
            self._begin(ns)
            return None
        # d is normalized by the current scene depth Z_k. Keep every
        # displacement in units of a common unknown Z_0. For a dominant
        # front-facing surface, Z_(k+1) / Z_k is approximately 1 - d_z.
        step = old @ self.ic @ d * self.relative_depth
        self.disp += step
        self.relative_depth *= 1.-d[2]
        # Avoid integrating expansion errors indefinitely across scene changes.
        if not .2 <= self.relative_depth <= 5.:
            self._validated_scale = None
            self.conflicts = 0
            self.relative_depth = 1.
            self.blocks.clear()
            self.fit.clear()
            self._begin(ns)
            return None
        self.step = step
        self.lever_step = (self.R-old) @ self.arm
        duration = self.block_ns if self.has_scale else self.startup_ns
        if ns-self.start_ns < duration:
            return None
        start, dt = self.start_ns, self.elapsed
        lever = (self.R-self.start_R) @ self.arm / dt
        block = _Block(dt, self.disp/dt, lever, self.dv, self.dp/dt)
        self.blocks.append(block)
        self._begin(ns)
        sample = self._estimate(start, ns, block)
        if sample is not None:
            self.has_scale = True
        return sample

    @staticmethod
    def _supports(scale, xx, xy, yy):
        # At the previous scale, require ||scale*x - y|| to be smaller
        # than BOTH signal norms. A large magnitude mismatch or an opposing
        # direction still counts as a conflict. No new evidence is added.
        return 2 * scale * xy > max(scale * scale * xx, yy)

    def _compatible(self, ns, xx, xy, yy):
        """Can an inconclusive change coexist with the last accepted scale?"""
        return (self._validated_scale is not None and len(self.fit) >= 2
                and self.conflicts < 2 and ns - self.fit[0][0] <= self.FIT_NS
                and self._supports(self._validated_scale, xx, xy, yy))

    def prior_deadline_ns(self, scale, ns):
        """Require the newest admitted change and another live one to agree."""
        if len(self.fit) < 2 or self.conflicts >= 2:
            return None
        rows = reversed(self.fit)
        t, xx, xy, yy = next(rows)[:4]
        if not self._supports(scale, xx, xy, yy):
            return None
        for row in rows:
            t, xx, xy, yy = row[:4]
            if ns - t > self.FIT_NS:
                break
            if self._supports(scale, xx, xy, yy):
                return t + self.FIT_NS
        return None

    def _ramp_fit(self, scale, xx, xy, yy):
        """Remove a shared linear acceleration error from admitted changes.

        For a(t) = a0 + j*t, integrating the mean velocity over each of
        three blocks and taking the same unequal-spacing difference as
        the flow leaves k*j. Project that time column out of both signals
        before estimating the slope. No additional IMU integration.
        """
        error = yy - 2*scale*xy + scale*scale*xx
        if len(self.fit) < 5 or error < len(self.fit)*.015**2:
            return None
        kk = 0.
        kx, ky = np.zeros(3), np.zeros(3)
        for row in self.fit:
            k, x, y = row[4:]
            kk += k*k
            kx += k*x
            ky += k*y
        # A drift term must not explain away the excitation for scale.
        fx = xx - (kx @ kx)/kk
        fy = yy - (ky @ ky)/kk
        cross = xy - (kx @ ky)/kk
        if fx < .5*xx or fy <= 0 or cross < .93*np.sqrt(fx*fy):
            return None
        corrected = cross/fx
        if fy - corrected*cross > .5*error:
            return None
        return corrected, cross/np.sqrt(fx*fy), (ky-corrected*kx)/kk

    def _estimate(self, start, ns, block):
        def change(a, b):
            # Mean camera velocity difference, up to a constant acceleration.
            return a.dv - a.mean_dv + b.mean_dv + b.lever - a.lever

        if len(self.blocks) == 3:
            a, b, c = self.blocks
            # Unequal midpoint spacing matters with variable camera rates.
            ratio = (b.dt+c.dt)/(a.dt+b.dt)
            x = c.flow - b.flow - ratio*(b.flow-a.flow)
            y = change(b, c) - ratio*change(a, b)
            xx, xy, yy = x @ x, x @ y, y @ y
            # Require excitation in both instruments. A lone noisy image
            # expansion cannot start the metric fit.
            if xx > .03**2 and yy > .015**2:
                if xy > .75*np.sqrt(xx*yy):
                    row = (ns, xx, xy, yy)
                    if self.scale_ramp:
                        k = (b.dt+c.dt)*(a.dt+b.dt+c.dt)/6
                        row += (k, x, y)
                    self.fit.append(row)
                    self.conflicts = 0
                elif not self._compatible(ns, xx, xy, yy):
                    self.conflicts += 1
                    if self.conflicts >= 3:
                        self.fit.clear()
        self._validated_scale = None
        while self.fit and ns-self.fit[0][0] > self.FIT_NS:
            self.fit.popleft()
        if len(self.fit) < 2 or self.conflicts >= 2:
            return None
        xx, xy, yy = (sum(row[i] for row in self.fit) for i in (1, 2, 3))
        # Symmetric magnitude ratio (reduced major axis). Ordinary y-on-x
        # regression attenuates the scale when flow itself is noisy.
        depth = np.sqrt(yy/xx)
        current_depth = depth*self.relative_depth
        if not .1 < current_depth < 10:
            return None
        coherence = xy/np.sqrt(xx*yy)
        if coherence < (.93 if len(self.fit) == 2 else .8):
            return None
        # Keep the raw compatibility check in the same coordinates as the
        # next incoming row. A trend cannot bootstrap or rescue a rejected fit.
        self._validated_scale = depth
        raw_depth, ramp = None, None
        if self.scale_ramp:
            candidate = self._ramp_fit(depth, xx, xy, yy)
            if candidate is not None and .1 < candidate[0]*self.relative_depth < 10:
                raw_depth = current_depth
                depth, coherence, ramp = candidate
                current_depth = depth*self.relative_depth
        return Sample(start, ns, self.R.T @ (depth*block.flow-block.lever),
                      current_depth, coherence, raw_depth, ramp)
