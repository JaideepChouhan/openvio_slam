"""Fill unused KLT capacity with short tracks for the display map only."""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class _Track:
    pt: np.ndarray
    observations: list

    @property
    def n_observations(self):
        return len(self.observations)


class SpatialTracks:
    # Bound the extra DLT work even when the primary tracker is starved.
    MAX_EXTRA = 24
    REFILL_INTERVAL = 4
    MIN_FREE = 3
    MARGIN = 12
    RADIUS = 10
    CONTRAST_KERNEL = np.ones((21, 21), np.uint8)

    def __init__(self, frontend, orb, min_views, window):
        self.limit = frontend.get('max_active')
        if type(self.limit) is not int or self.limit <= 0:
            raise ValueError('spatial_tracks requires a positive max_active')
        self.orb = orb
        self.min_views = min_views
        self.window = window
        self.fast = cv2.FastFeatureDetector_create(frontend['fast_threshold'])
        self.contrast_floor = max(1, frontend['fast_threshold'])
        self.clear()

    def clear(self):
        self.live = []
        self.retired = []
        self.last_detect = -self.REFILL_INTERVAL

    @property
    def n_active(self):
        return len(self.live)

    @property
    def points(self):
        return np.asarray([t.pt for t in self.live], dtype=np.float32).reshape(-1, 2)

    def advance(self, frame_id, points, valid, shape, camera):
        """Consume the tail of one shared forward KLT pass."""
        h, w = shape
        kept = []
        for track, pt, ok in zip(self.live, points, valid, strict=True):
            if ok and 0 <= pt[0] < w and 0 <= pt[1] < h:
                track.pt = pt.copy()
                track.observations.append((frame_id, camera.rectified_to_normalized(pt)))
                if track.n_observations < self.window:
                    kept.append(track)
                    continue
            self.retired.append(track)
        self.live = kept

    def update(self, frame_id, gray, primary, camera, *, moving, busy, previous=None):
        """Yield slots to primary refills first, then return mature map candidates."""
        capacity = min(self.MAX_EXTRA, max(0, self.limit - len(primary))) if len(primary) else 0
        self.retired.extend(self.live[capacity:])
        del self.live[capacity:]
        batch, self.retired = self.retired, []
        if busy:
            return []
        free = capacity - self.n_active
        if moving and free >= self.MIN_FREE and frame_id - self.last_detect >= self.REFILL_INTERVAL:
            self.last_detect = frame_id
            occupied = list(primary) + [t.pt for t in self.live]
            for pt in self._select(gray, occupied, free, previous):
                obs = (frame_id, camera.rectified_to_normalized(pt))
                self.live.append(_Track(pt, [obs]))
        return [t for t in batch if t.n_observations >= self.min_views]

    def _motion_order(self, gray, previous, keys):
        """Order existing corners by change relative to local contrast.

        Use an inner patch for change and the KLT window for intensity range.
        One range factor normalizes the change, the second favors lower
        contrast. The floor limits amplification of noise. This is a ranking
        heuristic only, with no conversion of intensity to motion or depth.
        """
        x, y = cv2.KeyPoint_convert(keys).astype(np.int32).T
        # An unnormalized 15 x 15 sum fits uint16 (maximum 57,375).
        delta = cv2.absdiff(gray, previous)
        change = cv2.boxFilter(delta, cv2.CV_16U, (15, 15), normalize=False)[y, x]
        if not change.any():
            return None
        span = cv2.morphologyEx(gray, cv2.MORPH_GRADIENT, self.CONTRAST_KERNEL)[y, x]
        score = change / np.square(span.astype(float) + self.contrast_floor)
        return np.argsort(-score, kind='stable')

    def _select(self, gray, occupied, free, previous=None):
        h, w = gray.shape
        rows, cols = self.orb.grid_rows, self.orb.grid_cols
        mask = self.orb.create_exclusion_mask(gray.shape, occupied, self.RADIUS)
        counts = [0] * (rows * cols)

        def cell(x, y):
            return (int(y) * rows // h) * cols + int(x) * cols // w

        for x, y in occupied:
            if 0 <= x < w and 0 <= y < h:
                counts[cell(x, y)] += 1

        keys = self.fast.detect(gray, mask)
        if not keys:
            return
        order = None
        if previous is not None and previous.shape == gray.shape:
            order = self._motion_order(gray, previous, keys)

        # Both policies enforce the same per-cell ceiling and pixel spacing.
        # With motion evidence, take the strongest normalized changes first.
        # Otherwise reproduce the original occupancy-first grid selection.
        candidates = (sorted(keys, key=lambda k: -k.response) if order is None
                      else (keys[i] for i in order))
        ranked = []
        m = self.MARGIN
        for kp in candidates:
            x, y = map(int, kp.pt)
            if not (m <= x < w - m and m <= y < h - m and mask[y, x]):
                continue
            i = cell(x, y)
            if counts[i] >= self.orb.max_per_cell:
                continue
            if order is None:
                ranked.append((counts[i], -kp.response, x, y))
            else:
                yield np.float32([x, y])
                free -= 1
                if free == 0:
                    return
            counts[i] += 1
            cv2.circle(mask, (x, y), self.RADIUS, 0, -1)
        for _, _, x, y in sorted(ranked)[:free]:
            yield np.float32([x, y])
