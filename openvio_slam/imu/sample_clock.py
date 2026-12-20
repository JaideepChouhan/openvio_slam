"""Map an ordered stream of Arduino uint32 milliseconds to ROS nanoseconds."""
from collections import deque


class SampleClock:
    def __init__(self, baud, packet_bytes):
        self.wire_ns = round(packet_bytes * 10 * 1e9 / baud)  # 8N1
        self.last_tick = None
        self.last_ns = None
        self.elapsed_ns = 0
        self.offset = None
        self.anchors = deque(maxlen=100)
        self.rejected = 0
        self.resets = 0

    def map_batch(self, ticks, received_ns):
        """Return stamps or None for duplicates. Anchor only the newest packet."""
        if not ticks:
            return []
        elapsed = []
        for tick in ticks:
            if self.last_tick is not None:
                delta = (tick - self.last_tick) % (1 << 32)
                if delta == 0 or delta >= 1 << 31:
                    # A reboot can happen without the serial device reopening.
                    if tick < self.last_tick and tick < 10000 and self.last_tick - tick > 100:
                        self.resets += 1
                        self.offset = None
                        self.anchors.clear()
                        elapsed = [None] * len(elapsed)
                        self.elapsed_ns = 0
                    else:
                        self.rejected += 1
                        elapsed.append(None)
                        continue
                else:
                    self.elapsed_ns += delta * 1_000_000
            self.last_tick = tick
            elapsed.append(self.elapsed_ns)
        if elapsed[-1] is not None:
            self.anchors.append(received_ns - self.wire_ns - self.elapsed_ns)
            # The shortest observed queueing delay gives the tightest bound.
            # Slew the estimate by at most 0.1 ms per read to avoid time steps.
            target = min(self.anchors)
            if self.offset is None:
                self.offset = target
            else:
                self.offset += max(-100_000, min(100_000, target - self.offset))
        stamps = []
        for value in elapsed:
            if value is None or self.offset is None:
                stamps.append(None)
                continue
            stamp = value + self.offset
            if self.last_ns is not None and stamp <= self.last_ns:
                self.rejected += 1
                stamps.append(None)
                continue
            self.last_ns = stamp
            stamps.append(stamp)
        return stamps
