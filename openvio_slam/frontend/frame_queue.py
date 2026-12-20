"""Bound the camera backlog while retaining short arrival bursts."""
from collections import deque
from threading import Condition
from time import monotonic


class FrameQueue:
    """Keep two frames. Prefer the newest if its predecessor waited too long."""

    def __init__(self, burst_budget_s=0.025, clock=monotonic):
        self._budget = burst_budget_s
        self._clock = clock
        self._ready = Condition()
        self._items = deque(maxlen=2)
        self._waits = deque(maxlen=150)
        self._drops = 0

    def put(self, frame):
        with self._ready:
            if len(self._items) == self._items.maxlen:
                self._drops += 1  # deque evicts the oldest
            self._items.append((self._clock(), frame))
            self._ready.notify()

    def get(self):
        with self._ready:
            self._ready.wait_for(lambda: self._items)
            now = self._clock()
            if len(self._items) > 1 and now - self._items[0][0] > self._budget:
                self._items.popleft()
                self._drops += 1
            arrival, frame = self._items.popleft()
            self._waits.append(now - arrival)
            return frame

    def stats(self):
        with self._ready:
            return self._drops, tuple(self._waits)
