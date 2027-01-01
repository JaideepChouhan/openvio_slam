"""Causal scale revisions for the short-window display map only."""
import numpy as np


class ScaleRefinement:
    """Keep one scale and camera pivot per live point in the map ring.

    Scaling the point and all local camera centers about the same pivot
    leaves projected pixels unchanged. Each optical depth scales by the
    same ratio, so checking the two extrema protects every original view.
    """

    # Revising an entire cohort needs closer agreement than accepting
    # one flow sample. Reuse the observer's normalized fit correlation.
    MIN_COHERENCE = .90

    def __init__(self, capacity, limits):
        self.limits = limits
        self.epoch = np.full(capacity, -1, dtype=np.int64)
        self.support = np.empty(capacity, dtype=np.int32)
        self.pivot = np.empty((capacity, 3), dtype=np.float32)
        self.scale = np.empty(capacity)
        self.bounds = np.empty((capacity, 2))
        self.trace_ids = np.empty(capacity, dtype=np.int64)
        self.pending = False

    def clear(self):
        if self.pending:
            self.epoch.fill(-1)
            self.pending = False

    def record(self, start, spans, pivot, motion, trace_start=None):
        """Replace metadata for the same slots as a ring write, including wraps."""
        n = len(spans)
        slots = (start + np.arange(n)) % len(self.epoch)
        self.epoch[slots] = -1
        if (pivot is None or not motion.active or motion.continuing
                or not motion.observer.fit):
            return
        fit = motion.observer.fit
        self.epoch[slots] = fit[-1][0]
        self.support[slots] = len(fit)
        self.pivot[slots] = pivot
        self.scale[slots] = motion.scale
        self.bounds[slots] = np.asarray(spans)/motion.scale
        if trace_start is not None:
            self.trace_ids[slots] = trace_start + np.arange(n)
        self.pending = True

    def update(self, points, motion, sample, trace=None):
        """Only a new fit sharing evidence with the original may revise depth."""
        if not self.pending:
            return
        fit = motion.observer.fit
        if not motion.active or not fit:
            self.clear()
            return
        if (sample is None or motion.continuing or fit[-1][0] != motion.ns
                or not sample.coherence >= self.MIN_COHERENCE):
            return
        # An old row expiring can alter the fit without improving its support.
        slots = np.flatnonzero(self.epoch >= fit[0][0])
        if not len(slots):
            self.clear()
            return
        new = motion.scale
        low, high = (self.bounds[slots]*new).T
        slots = slots[(self.support[slots] <= len(fit)) &
                      (low >= self.limits.min_depth_m) & (high <= self.limits.max_depth_m)]
        if not len(slots):
            return
        ratio = new/self.scale[slots]
        center = self.pivot[slots]
        points[slots] = center + ratio[:, None]*(points[slots]-center)
        self.scale[slots] = new
        self.support[slots] = len(fit)
        if trace is not None:
            trace(self.trace_ids[slots], ratio)
