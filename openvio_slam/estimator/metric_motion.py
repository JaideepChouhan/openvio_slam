"""Causal short-range odometry output. Never a second Kalman measurement."""
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from ..utils.quaternion import rot_to_quat


@dataclass
class _View:
    frame_id: int
    R_GC: np.ndarray
    p_GC: np.ndarray


class MetricMotion:
    """Track camera displacement in units of the observer's reference depth.

    Use filter attitude and fallback increments. A short local window allows
    display triangulation without feeding the same pixels back to the filter.
    """

    # Only the alignment between the output and its reference is limited.
    # Physical translation and body twist do not share this budget.
    CORRECTION_MPS = .05
    MAX_PENDING_M = .10

    def __init__(self, state, observer, limits, ns, *, attitude_anchor=None, position_anchor=False):
        if position_anchor and attitude_anchor is None:
            raise ValueError('position_anchor requires attitude_anchor')
        self.observer = observer
        self.limits = limits
        self.window = deque(maxlen=state.max_window)
        self.origin_R = state.R_GI
        self.rotation = self.origin_R
        self.attitude_anchor = attitude_anchor
        self.position_anchor = position_anchor
        self._view_center = self._previous_match = None
        self._alignment = np.zeros(3)
        self._target_scale = None
        self.ns = ns
        self.position = state.p_GI.copy()
        self.velocity = state.v_GI.copy()
        self.raw = self.position.copy()
        self._reference = self.position.copy()
        self.started = self.active = False
        self.scale = None
        self._fit_deadline = None
        self._prior_deadline = None
        self._anchor(self.origin_R, ns)

    def _anchor(self, R, ns):
        self.start_ns = ns
        self.center = self._reference + R @ self.observer.arm
        self.displacement = np.zeros(3)
        self.axis_error = self._axis_error(R)

    def _axis_error(self, R):
        # A rotation discrepancy masquerades as displacement of a static
        # point on the optical axis. Split it equally between the two
        # attitude estimates as a heuristic, without claiming independence.
        o = self.observer
        return .5 * o.relative_depth * ((self.origin_R @ o.R - R) @ o.ic[:, 2])

    @property
    def quaternion(self):
        return rot_to_quat(self.rotation)

    @property
    def continuing(self):
        return self._prior_deadline is not None

    def _update_scale(self, ns, sample):
        o = self.observer
        if o.step is None or o.conflicts >= 2 or not o.fit or ns - o.fit[-1][0] > o.FIT_NS:
            self.scale = None
        elif sample is not None:
            self.scale = sample.depth_m / o.relative_depth
            self._fit_deadline = o.fit[-1][0] + o.FIT_NS
            self._prior_deadline = None
        elif o.start_ns == ns:
            # Expiry can destabilize a pooled fit even as a new admitted
            # change confirms the active scale. Keep the original deadline
            # and never create a new velocity sample from this continuation.
            if self.active and (self.continuing or o.fit[-1][0] == ns):
                self._prior_deadline = o.prior_deadline_ns(self.scale, ns)
            else:
                self._prior_deadline = None
            if not self.continuing:
                self.scale = None
        if self.continuing and (self.scale is None or
                                ns > min(self._fit_deadline, self._prior_deadline) or
                                not .1 < self.scale * o.relative_depth <= self.limits.max_depth_m):
            self.scale = None
            self._prior_deadline = None

    def _advance_output(self, delta, dt):
        # Keep one bounded residual through handoffs. A correction to the
        # filter's past trajectory is not an instantaneous body movement.
        predicted = self.position + delta
        residual = self._reference - predicted
        distance = np.linalg.norm(residual)
        limit = self.CORRECTION_MPS * dt
        if distance <= limit:
            self.position = self._reference.copy()
            return
        direction = residual / distance
        self.position = predicted + limit * direction
        if distance - limit > self.MAX_PENDING_M:
            self._reference = self.position + self.MAX_PENDING_M * direction

    def _align_camera(self, ns):
        """Move the local origin only on corroborated metric revisits."""
        anchor = self.attitude_anchor
        if not self.active or self.continuing:
            self._previous_match = None
            return
        if anchor.check_ns != ns or self._view_center is None:
            return
        previous, self._previous_match = self._previous_match, None
        match = anchor.displacement(self.rotation, self.scale*self.observer.relative_depth,
                                    self.limits)
        if match is None:
            return
        displacement, depth = match
        camera = self._reference + self.rotation @ self.observer.arm
        # Compare offsets in the original local frame, even while slewing.
        offset = self._view_center + displacement - camera + self._alignment
        if np.linalg.norm(offset) > self.MAX_PENDING_M:
            return
        self._previous_match = ns, offset, depth
        if previous is None:
            return
        stamp, prior, prior_depth = previous
        if (ns-stamp > 500_000_000 or abs(depth-prior_depth) > .2*prior_depth
                or np.linalg.norm(offset-prior) > .03):
            return
        change = .5 * (.5*(prior + offset) - self._alignment)
        # Spend at most half a check period's correction budget. Shift
        # both targets together so the next local step cannot undo it.
        limit = .5 * self.CORRECTION_MPS * anchor.PERIOD_NS * 1.e-9
        change *= min(1., limit/max(np.linalg.norm(change), 1.e-12))
        self._alignment += change
        self._reference += change
        self.center += change

    def update(self, ns, state, sample, gray=None):
        o = self.observer
        R = state.R_GI
        dt = (ns-self.ns)*1.e-9
        self.ns = ns
        was_active = self.active
        self._update_scale(ns, sample)
        if o.step is not None:
            step = self.origin_R @ o.step
            self.displacement += step
        # Mapping's near cutoff is a point-admission rule. Do not switch
        # odometry sources each time a surface crosses that boundary.
        self.active = (self.scale is not None and
                       .1 < self.scale*o.relative_depth <= self.limits.max_depth_m)
        # This blend is part of the translation model and legacy output.
        # With a visual anchor, publish the corrected filter rotation instead.
        # Keep visual drift corrections out of velocity and lever-arm steps.
        if self.active or self.started:
            self.started = True
            angle = cv2.Rodrigues(R.T @ self.origin_R @ o.R)[0]
            weight = min(1./3., np.deg2rad(2.)/max(np.linalg.norm(angle), 1.e-12))
            R = R @ cv2.Rodrigues(weight*angle)[0]
        step_rotation = R
        self.rotation = R
        if self.attitude_anchor is not None:
            self.rotation = self.attitude_anchor.update(ns, gray, state.R_GI)
        if self.position_anchor:
            # Use the same attitude for both directions of the lever-arm
            # transform. Keep alignment changes out of the physical twist.
            R = self.rotation
        if self.active:
            # Expiring old fit rows can change the scale without a new
            # measurement. Do not retroactively rescale the whole path.
            if (not self.position_anchor or not was_active or
                    (sample is not None and o.fit[-1][0] == ns)):
                self._target_scale = self.scale
            target = self.center + self._target_scale * (
                self.displacement + self._axis_error(R) - self.axis_error) - R @ o.arm
            # Bound the speed of scale/attitude corrections. Never snap to
            # the first fit or treat alignment corrections as physical twist.
            delta = (step_rotation @ o.R.T) @ (self.scale*o.step - o.lever_step)
            correction = target - self._reference - delta
            gain = min(1., dt/.5, self.CORRECTION_MPS*dt/max(np.linalg.norm(correction), 1.e-12))
            self._reference += delta + gain*correction
            self.velocity = delta/dt
        else:
            self._reference += state.p_GI - self.raw
            # Velocity represents the right endpoint. Do not extrapolate it
            # across a gap longer than the observer can track.
            delta = state.v_GI * dt if dt <= o.MAX_PAIR_NS * 1.e-9 else np.zeros(3)
            self.velocity = state.v_GI.copy()
        if self.position_anchor:
            self._align_camera(ns)
        self._advance_output(delta, min(dt, o.MAX_PAIR_NS * 1.e-9))
        if (self.position_anchor and self._view_center is None and
                self.attitude_anchor.reference is not None):
            self._view_center = self.position + R @ o.arm
        self.raw = state.p_GI.copy()
        if (o.step is None or (was_active and not self.active) or o.conflicts >= 2 or
                (not self.active and ns-self.start_ns >= o.FIT_NS) or
                self.displacement @ self.displacement > 1.):
            self._anchor(R, ns)
        if was_active != self.active:
            self.window.clear()
        if self.active:
            # Local gyro poses and unscaled centers, bounded by clone count.
            center = self.window[-1].p_GC + o.step if self.window else np.zeros(3)
            self.window.append(_View(state.camera_window[-1].frame_id, o.R @ o.ic, center))

    def cameras(self, state):
        """Anchor all views to the current camera using one consistent scale."""
        if not self.active:
            align = self.rotation @ state.R_GI.T
            return [_View(c.frame_id, align @ c.R_GC, self.position + align @ (c.p_GC-self.raw))
                    for c in state.camera_window]
        R = self.rotation
        align = R @ self.observer.R.T
        center = self.position + R @ self.observer.arm
        last = self.window[-1].p_GC
        return [_View(c.frame_id, align @ c.R_GC, center + self.scale*(align @ (c.p_GC-last)))
                for c in self.window]
