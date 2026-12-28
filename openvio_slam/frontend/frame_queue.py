"""Bound the camera backlog while retaining short arrival bursts."""
from collections import deque
from math import isfinite
from threading import Condition
from time import monotonic


class FrameQueue:
    """One consumer. Allow bounded recovery only while queue delay is falling."""

    def __init__(self, burst_budget_s=0.025, clock=monotonic, capacity=2,
                 period_s=None):
        if capacity < 1 or not isfinite(burst_budget_s) or burst_budget_s < 0:
            raise ValueError("Invalid frame queue limits")
        if period_s is not None and (not isfinite(period_s) or period_s <= 0):
            raise ValueError("Invalid camera period")
        self._period = period_s
        self._budget = burst_budget_s
        # Leave headroom for transport and processing inside the IMU lag limit.
        self._grace = min(2*period_s, .14) if period_s is not None else 0.
        self._clock = clock
        self._ready = Condition()
        self._items = deque(maxlen=capacity)
        self._waits = deque(maxlen=150)
        self._overflow = self._expired = self._retained_late = 0
        self._recovering = False

    def put(self, frame):
        with self._ready:
            if len(self._items) == self._items.maxlen:
                self._overflow += 1
            self._items.append((self._clock(), frame))
            self._ready.notify()

    def get(self):
        with self._ready:
            self._ready.wait_for(lambda: self._items)
            now = self._clock()
            age = now - self._items[0][0]
            # Try the oldest frame once after a stall. If service cannot catch
            # up, revert to the ordinary deadline until the backlog clears.
            if self._period is not None:
                if not self._waits or self._waits[-1] <= self._period:
                    self._recovering = True
                elif age >= self._waits[-1] and self._waits[-1] > self._budget:
                    self._recovering = False
            deadline = self._budget + (self._grace if self._recovering else 0.)
            while len(self._items) > 1 and now - self._items[0][0] > deadline:
                self._items.popleft()
                self._expired += 1
            arrival, frame = self._items.popleft()
            wait = now - arrival
            if self._recovering and self._budget < wait <= deadline:
                self._retained_late += 1
            self._waits.append(wait)
            return frame

    def busy(self):
        """Display mapping can yield to a waiting camera frame."""
        with self._ready:
            return self._period is not None and bool(
                self._items or (self._waits and self._waits[-1] > self._period))

    def counts(self):
        with self._ready:
            return self._overflow, self._expired, self._retained_late

    def stats(self):
        with self._ready:
            return self._overflow + self._expired, tuple(self._waits)
