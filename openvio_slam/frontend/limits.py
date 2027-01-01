"""Opt-in camera work budget and sparse display-map admission limits."""
from dataclasses import dataclass
from math import isfinite, radians, sin

import numpy as np


class FramePacer:
    """Pace by source stamps. Optionally lock the grid to the IMU start.

    A 15 Hz phone can alternate 40 and 80 ms gaps. Reserve at most one
    extra slot for that jitter. An outage never creates a growing credit.
    """
    def __init__(self, hz):
        if type(hz) not in (float, int) or not 0 < hz <= 120:
            raise ValueError("camera_hz must be in (0, 120]")
        self.period_ns = round(1e9/hz)
        self.next_ns = None
        self.skipped = 0
        self._origin = self._last = None

    def anchor(self, ns):
        """Align the camera budget once, independent of the first image."""
        if self._origin is None:
            self._origin = ns
            self.next_ns = None

    def accept(self, stamp):
        ns = stamp.sec*10**9 + stamp.nanosec
        if self._origin is not None:
            period = self.period_ns
            if ((self._last is not None and ns-self._last < period//4) or
                    (self.next_ns is not None and ns < self.next_ns-period)):
                self.skipped += 1
                return False
            if self.next_ns is None or ns-self.next_ns >= period:
                self.next_ns = ns - (ns-self._origin) % period
            self.next_ns += period
            self._last = ns
            return True
        if self.next_ns is not None and ns < self.next_ns-self.period_ns//4:
            self.skipped += 1
            return False
        if self.next_ns is None or ns-self.next_ns >= self.period_ns:
            self.next_ns = ns
        self.next_ns += self.period_ns
        return True


@dataclass(frozen=True)
class MapLimits:
    min_depth_m: float
    max_depth_m: float
    min_parallax_deg: float
    max_error_px: float
    min_views: int

    def __post_init__(self):
        numbers = self.min_depth_m, self.max_depth_m, self.min_parallax_deg, self.max_error_px
        if (not all(type(x) in (int, float) and isfinite(x) and x > 0 for x in numbers)
                or self.min_depth_m >= self.max_depth_m or self.min_parallax_deg >= 180
                or type(self.min_views) is not int or self.min_views < 3):
            raise ValueError("Invalid map admission limits")

    def has_baseline(self, cameras, camera):
        """Cheap necessary condition for any display point in this window.

        Actual range is at least min_depth_m. The two measured bearings can
        each differ from a true bearing by at most the normalized pixel error
        in radians. The camera bounding-box diagonal bounds every baseline.
        """
        if len(cameras) < self.min_views:
            return False
        angle = radians(self.min_parallax_deg) - 2*self.max_error_px/min(camera.fx, camera.fy)
        if angle <= 0:
            return True
        minimum = 2*self.min_depth_m*sin(angle/2)
        extent = np.ptp([c.p_GC for c in cameras], axis=0)
        return extent @ extent >= minimum**2

    def accepts(self, point, poses, observations, camera):
        """Require depth and reprojection support throughout the observed track."""
        return self.depth_span(point, poses, observations, camera) is not None

    def depth_span(self, point, poses, observations, camera):
        """Return the optical depth extrema only after full admission."""
        if len(poses) < self.min_views or len(poses) != len(observations):
            return None
        near, far = self.max_depth_m, self.min_depth_m
        for (rotation, center), uv in zip(poses, observations):
            x, y, z = rotation.T @ (point-center)
            if not self.min_depth_m <= z <= self.max_depth_m:
                return None
            du, dv = camera.fx*(x/z-uv[0]), camera.fy*(y/z-uv[1])
            if not du*du+dv*dv <= self.max_error_px**2:
                return None
            near, far = min(near, z), max(far, z)
        return near, far
