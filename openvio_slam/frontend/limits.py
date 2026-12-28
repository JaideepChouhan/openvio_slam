"""Opt-in camera work budget and sparse display-map admission limits."""
from dataclasses import dataclass
from math import isfinite


class FramePacer:
    """Timestamp-based admission. Allow jitter, never accrue catch-up credit."""
    def __init__(self, hz):
        if type(hz) not in (float, int) or not 0 < hz <= 120:
            raise ValueError("camera_hz must be in (0, 120]")
        self.period_ns = round(1e9/hz)
        self.next_ns = None
        self.skipped = 0

    def accept(self, stamp):
        ns = stamp.sec*10**9 + stamp.nanosec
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

    def accepts(self, point, poses, observations, camera):
        """Require depth and reprojection support throughout the observed track."""
        if len(poses) < self.min_views or len(poses) != len(observations):
            return False
        for (rotation, center), uv in zip(poses, observations):
            x, y, z = rotation.T @ (point-center)
            if not self.min_depth_m <= z <= self.max_depth_m:
                return False
            du, dv = camera.fx*(x/z-uv[0]), camera.fy*(y/z-uv[1])
            if not du*du+dv*dv <= self.max_error_px**2:
                return False
        return True
