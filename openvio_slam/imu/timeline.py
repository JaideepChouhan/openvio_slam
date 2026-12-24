"""One producer, one frame consumer. All ordering uses integer nanoseconds."""
from collections import Counter, deque
from threading import Condition


def camera_stamp(stamp, offset_ns):
    """Convert a camera header to IMU time without modifying the input message."""
    if not offset_ns:
        return stamp
    seconds, nanos = divmod(stamp.nanosec + offset_ns, 10**9)
    return type(stamp)(sec=stamp.sec + seconds, nanosec=nanos)


class ImuTimeline:
    FLOW_TIMEOUT_NS = 500_000_000

    def __init__(self, capacity=300, max_lag_ns=500_000_000):
        self.queue = deque(maxlen=capacity)
        self.ready = Condition()
        self.max_lag_ns = max_lag_ns
        self.rejected = Counter()
        self.latest = None
        self.cursor = None
        self.left = None
        self._pending_reset = None
        self.last_reset = None
        self.reset_counts = Counter()
        self.resets = 0
        self.lag_ns = 0

    def add(self, ns, gyro, accel):
        with self.ready:
            if ns <= 0 or (self.latest is not None and ns <= self.latest):
                self.rejected['imu_order'] += 1
                return False
            if self.latest is not None and ns - self.latest > 50_000_000:
                self.queue.clear()
                self._pending_reset = ('imu_gap', ns - self.latest)
            if len(self.queue) == self.queue.maxlen and not self._pending_reset:
                self._pending_reset = ('imu_overflow', ns - self.queue[0][0])
            self.queue.append((ns, gyro, accel))
            self.latest = ns
            self.ready.notify()
            return True

    def take(self, target, timeout=.05, *, max_image_gap_ns=FLOW_TIMEOUT_NS):
        """Return (restart, steps) or None. Never extrapolate or rewind.

        Each step carries gyro, acceleration, propagation dt and the physical
        sample interval. A zero physical interval denotes interpolation only.
        """
        with self.ready:
            if target <= 0 or (self.cursor is not None and target <= self.cursor):
                self.rejected['image_order'] += 1
                return None
            if not self.ready.wait_for(
                    lambda: self.latest is not None and self.latest >= target, timeout):
                self.rejected['no_right'] += 1
                return None
            if self.latest - target > self.max_lag_ns:
                self.rejected['lag'] += 1
                return None
            cause = self._pending_reset
            if not cause and self.cursor is not None and target - self.cursor > max_image_gap_ns:
                cause = ('image_gap', target - self.cursor)
            restart = cause is not None
            if restart or self.left is None:
                if not self.queue or self.queue[0][0] > target:
                    self.rejected['no_left'] += 1
                    return None
                if restart:
                    # Never bridge outages with stale flow or old camera poses.
                    while len(self.queue) > 1 and self.queue[1][0] <= target:
                        self.queue.popleft()
                    self.last_reset = cause
                    self.reset_counts[cause[0]] += 1
                    self.resets += 1
                self.left = self.queue.popleft()
                self.cursor = self.left[0]
                self._pending_reset = None

            self.lag_ns = self.latest - target
            steps = []
            while self.queue and self.queue[0][0] <= target:
                ns, gyro, accel = self.queue.popleft()
                steps.append((gyro, accel, (ns - self.cursor) * 1e-9,
                              (ns - self.left[0]) * 1e-9))
                self.left = ns, gyro, accel
                self.cursor = ns
            if self.cursor < target:
                t0, g0, a0 = self.left
                t1, g1, a1 = self.queue[0]
                u = (target - t0) / (t1 - t0)
                steps.append((g0 + u * (g1 - g0), a0 + u * (a1 - a0),
                              (target - self.cursor) * 1e-9, 0.))
                self.cursor = target
            return restart, steps
