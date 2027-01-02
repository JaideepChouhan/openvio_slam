"""A long visual hold can distinguish a gyro bias shift from a slow turn."""
import numpy as np


class RestBias:
    """Separate the evidence that triggers calibration from fresh samples.

    Keep one fixed view for the whole stop. A sequence of tiny pairwise
    flows can conceal a real turn. The anchor must also remain stationary.
    Thresholds below are specific to the 640x480 indoor profile.
    """

    MAX_RATE = .007       # rad/s residual, immediate release
    MAX_FLOW = .25        # pixels between consecutive frames
    MAX_SHIFT = .35       # pixels since the start of the hold
    CHECK_NS = 500_000_000
    MIN_POINTS = 15
    MAX_POINTS = 32

    def __init__(self, seconds, *, confirm_stops=False):
        if type(seconds) not in (int, float) or not 2 <= seconds <= 10:
            raise ValueError("rest_bias_s must be between 2 and 10 seconds")
        self.window_ns = round(seconds * 1e9)
        self.confirm_stops = confirm_stops
        self.total = np.zeros(3)
        self.renewals = 0
        self.reset()

    def reset(self):
        self.image = self.points = None
        self.fixed_view = False
        self.holding = self.pending = False
        self.duration = 0.
        self.total.fill(0.)

    def sample(self, gyro, dt, physical_dt, bias):
        """Return whether to propagate a stationary rotation for this step."""
        if self.image is None:
            return False
        residual = gyro - bias
        if not residual @ residual <= self.MAX_RATE**2:
            self.reset()
            return False
        # No extra evidence from interpolated samples. During a fresh
        # calibration omit samples that straddle a camera boundary too.
        if physical_dt and (not self.holding or physical_dt == dt):
            self.duration += physical_dt
            self.total += physical_dt * gyro
        return self.holding

    def frame(self, ns, gray, points, valid, flow, klt, estimator, stationary):
        """Return True only when a fresh bias prior has been installed."""
        if self.confirm_stops and self.image is not None and ns - self.seen > 150_000_000:
            self.reset()
        if flow is not None and not 0 <= flow <= self.MAX_FLOW:
            self.reset()
            return False
        if self.image is None:
            if not stationary or flow is None or np.count_nonzero(valid) < self.MIN_POINTS:
                return False
            self.image = gray
            self.points = points[valid][:self.MAX_POINTS].copy()
            self.start = self.checked = self.seen = ns
            return False

        # Feature cohorts can retire together. Allow one missing frame,
        # never an extended interval without fresh image evidence.
        if flow is not None:
            self.seen = ns
        if ns - self.seen > 150_000_000:
            self.reset()
            return False
        complete = ns - self.start >= self.window_ns
        if not complete and (not (self.holding or self.confirm_stops)
                             or ns - self.checked < self.CHECK_NS):
            return False
        tracked, ok = klt.track(self.image, gray, self.points)
        self.checked = ns
        if (np.count_nonzero(ok) < self.MIN_POINTS or
                not np.median(np.linalg.norm(tracked[ok] - self.points[ok], axis=1)) < self.MAX_SHIFT):
            self.reset()
            return False
        self.fixed_view = True
        if not complete:
            return False
        if self.duration < (ns - self.start) * 1e-9 * (2/3):
            self.reset()
            return False

        mean = self.total / self.duration
        s = estimator.state
        variance = estimator.static_gyro_noise**2 / self.duration
        variance += estimator.sigma_bg**2 * self.duration / 3
        delta = mean - s.b_g
        # A screening threshold, not a claim of independent innovations.
        shifted = delta @ delta > 25 * (variance + np.max(s.P.diagonal()[9:12]))
        renewed = self.pending and shifted
        if renewed:
            estimator.renew_gyro_bias(mean, variance)
            self.renewals += 1
        self.pending = shifted and not renewed
        # A fixed view can suppress local map jumps, but cannot by itself
        # justify changing gyro propagation. Keep the bias-shift requirement.
        self.holding = self.pending or self.renewals > 0
        self.total.fill(0.)
        self.duration = 0.
        self.start = ns
        return renewed
