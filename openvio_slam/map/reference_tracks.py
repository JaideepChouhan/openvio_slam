"""Bounded display-only tracks from the estimator's fixed thumbnail."""
from collections import deque
from dataclasses import dataclass
from math import radians, sin

import numpy as np

from ..estimator.metric_motion import MapView


@dataclass
class _Observation:
    ns: int
    frame_id: int
    fraction: np.ndarray
    center: np.ndarray
    rotation: np.ndarray
    rays: dict


@dataclass
class _Track:
    id: int
    observations: list

    @property
    def n_observations(self):
        return len(self.observations)


class ReferenceTracks:
    """Join existing bidirectional matches by their original corner IDs.

    The reference can outlive the clone window. Store only the other views
    needed for one triangulation, never images or extra filter states.
    """

    MAX_ALIGNMENT_M = .03

    def __init__(self, limits):
        self.history = deque(maxlen=limits.min_views - 1)
        self.separation = 2*limits.min_depth_m*sin(radians(limits.min_parallax_deg)/2)
        self.reference = None
        self.emitted = set()

    def update(self, frame_id, motion, *, moving):
        anchor = motion.attitude_anchor
        if anchor.check_ns != motion.ns or anchor.reference is None:
            return
        if anchor.reference is not self.reference:
            self.history.clear()
            self.emitted.clear()
            self.reference = anchor.reference
            self.first = frame_id
            self.xy = (anchor.points-anchor.K[:2, 2])/anchor.K.diagonal()[:2]
            return
        match = motion.reference_match
        if not moving or match is None or anchor.pair is None:
            return
        origin, fraction, depth = match
        obs = motion.observer
        center = motion.position + motion.rotation @ obs.arm
        # Reject an unresolved handoff between odometry and the fixed view.
        if np.linalg.norm(center-origin-depth*fraction) > self.MAX_ALIGNMENT_M:
            return
        while self.history and motion.ns-self.history[0].ns > obs.FIT_NS:
            self.history.popleft()
        # Check both paths so that a slewing origin alone cannot add views.
        if min(np.linalg.norm(center-origin), depth*np.linalg.norm(fraction)) < self.separation:
            return
        for old in self.history:
            if min(np.linalg.norm(center-old.center),
                   depth*np.linalg.norm(fraction-old.fraction)) < self.separation:
                return

        uv = (anchor.pair[1]-anchor.K[:2, 2])/anchor.K.diagonal()[:2]
        rays = dict(zip(anchor.match_ids, uv))
        self.history.append(_Observation(motion.ns, frame_id, fraction, center,
                                         motion.rotation @ obs.ic, rays))
        if len(self.history) < self.history.maxlen:
            return
        common = set(rays).difference(self.emitted)
        for view in self.history:
            common.intersection_update(view.rays)
        if not common:
            return

        # One scale for all camera centers. Translate the entire bundle so
        # the newest camera agrees exactly with the published body and arm.
        base = center - depth*fraction
        views = [MapView(self.first, anchor.reference_GC, base)]
        views.extend(MapView(v.frame_id, v.rotation, base + depth*v.fraction) for v in self.history)
        tracks = [_Track(k, [(self.first, self.xy[k])] +
                         [(v.frame_id, v.rays[k]) for v in self.history])
                  for k in sorted(common)]
        return tracks, views
