"""Bounded output attitude correction for a revisited, near-frontal scene."""
import cv2
import numpy as np


class AttitudeAnchor:
    """Track one fixed thumbnail independently of the rolling feature window.

    The reference is relative to this initialization. Never inject a second
    observation from these pixels into the MSCKF or its covariance.
    """

    PERIOD_NS = 300_000_000
    MIN_POINTS = 18
    MAX_RATE = np.deg2rad(3.)

    def __init__(self, K, R_IC):
        self.K = np.diag([.5, .5, 1.]) @ K
        self.inverse = np.linalg.inv(self.K)
        self.ic = R_IC
        self.reference = None
        self.last_ns = self.check_ns = None
        self.previous = None
        self.offset = np.zeros(3)
        self.target = np.zeros(3)
        self._ray = None
        self.consistent = False
        self.pair = None
        self._misses = 0
        self._created_ns = None
        self._refreshed = False

    def _rotation(self, p, q):
        """Fit reference -> current rotation in calibrated camera axes."""
        self._ray = None
        if len(p) < self.MIN_POINTS:
            return None
        rotation = self._fit_plane(p, q, tight=False)
        if rotation is not None:
            return rotation
        # Nearby and distant surfaces can have different parallax. Try
        # once at half the pixel tolerance on the same bidirectional matches.
        return self._fit_plane(p, q, tight=True)

    def _fit_plane(self, p, q, *, tight):
        H, mask = cv2.findHomography(p, q, cv2.RANSAC, .6 if tight else 1.2,
                                     maxIters=150, confidence=.99)
        if H is None or mask is None or not np.isfinite(H).all():
            return None
        good = mask.ravel() != 0
        count = good.sum()
        if count < self.MIN_POINTS or 3 * count < len(p):
            return None
        # Preserve the dominant-plane path. At the wider tolerance a
        # minority plane needs more support and closer-to-rigid columns.
        minority = not tight and count < .65 * len(p)
        if minority and count < 24:
            return None
        x, y = p[good], q[good]
        # Reject narrow strips, large changes of viewpoint and poor fits.
        if (np.linalg.eigvalsh(np.cov(x.T))[0] < 20**2 or
                np.median(np.linalg.norm(x-y, axis=1)) > 40):
            return None
        projected = cv2.perspectiveTransform(x[:, None], H)[:, 0]
        tolerance = .3 if tight or minority else .5
        if np.median(np.linalg.norm(projected-y, axis=1)) > tolerance:
            return None
        # For a fronto-parallel plane K^-1 H K ~ R + t e_z^T / depth.
        # Translation affects only column 3. Require near-equal singular
        # values before projecting columns 1 and 2 onto orthonormal axes.
        h = self.inverse @ H @ self.K
        if h[2, 2] <= 0 or np.linalg.det(h) <= 0:
            return None
        u, s, vt = np.linalg.svd(h[:, :2], full_matrices=False)
        if s[1] <= 0 or s[0] > (1.025 if minority else 1.05)*s[1]:
            return None
        # Retain the third column in the same projective scale as R.
        self._ray = h[:, 2] / (.5 * (s[0] + s[1]))
        a, b = (u @ vt).T
        return np.column_stack((a, b, np.cross(a, b)))

    def _match(self, image):
        p = self.points
        options = dict(winSize=(17, 17), maxLevel=2,
                       criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 20, .02))
        q, forward, error = cv2.calcOpticalFlowPyrLK(self.reference, image, p, None, **options)
        back, reverse, _ = cv2.calcOpticalFlowPyrLK(image, self.reference, q, None, **options)
        keep = ((forward.ravel() == 1) & (error.ravel() < 18) & (reverse.ravel() == 1)
                & (np.linalg.norm(back-p, axis=1) < 1))
        self.match_ids = np.flatnonzero(keep)
        self.pair = p[keep], q[keep]
        self._misses = self._misses + 1 if len(self.pair[0]) < self.MIN_POINTS else 0
        return self._rotation(*self.pair)

    def refresh_startup(self, ns):
        """Discard an unusable initial image, once, before learning metric depth."""
        if self._created_ns is None:
            self._created_ns = ns
        if (self._refreshed or self._misses < 4 or ns-self._created_ns > 5_000_000_000 or
                ns-self.check_ns < self.PERIOD_NS):
            return False
        self.reference = self.previous = self.pair = None
        self._misses = 0
        self._refreshed = True
        return True

    def _observe(self, image, R_GI):
        if self.reference is None:
            points = cv2.goodFeaturesToTrack(image, 80, .01, 13, blockSize=5)
            if points is not None and len(points) >= self.MIN_POINTS:
                self.reference = image
                self.points = points.reshape(-1, 2)
                self.reference_GC = R_GI @ self.ic
                # A small plane slant can turn forward motion into apparent
                # pitch. Leave pitch about the initial horizontal transverse
                # axis to the gravity-aided filter. Keep yaw and image roll.
                axis = np.cross([0., 0., 1.], self.reference_GC[:, 2])
                norm = np.linalg.norm(axis)
                self.transverse = axis / norm if norm > 1.e-6 else None
            return None
        rotation = self._match(image)
        if rotation is None:
            return None
        self._relative = rotation
        observed = self.reference_GC @ rotation.T @ self.ic.T
        error = cv2.Rodrigues(observed @ R_GI.T)[0].ravel()
        return error if np.linalg.norm(error) < np.deg2rad(15.) else None

    def update(self, ns, gray, R_GI):
        """Preserve physical rotation and slew only the world-frame offset."""
        self.consistent = False
        dt = 0. if self.last_ns is None else (ns-self.last_ns)*1.e-9
        self.last_ns = ns
        if dt > .5:
            self.previous = None
            self.target = self.offset.copy()
        if self.check_ns is None or ns-self.check_ns >= self.PERIOD_NS:
            self.check_ns = ns
            self._ray = None
            self.pair = None
            error = self._observe(cv2.pyrDown(gray), R_GI)
            if (error is not None and self.previous is not None and
                    np.linalg.norm(error-self.previous) < np.deg2rad(2.)):
                self.consistent = True
                # Check agreement in all three axes before projecting.
                correction = .5 * (error + self.previous)
                axis = self.transverse
                if axis is None:  # vertical camera, roll and yaw coincide
                    correction[:2] = 0.
                else:
                    correction -= (correction @ axis) * axis
                self.target += (correction - self.target) / 3.
            else:
                self.target = self.offset.copy()
            self.previous = error
        delta = self.target - self.offset
        limit = self.MAX_RATE * np.clip(dt, 0., .1)
        self.offset += delta * min(1., limit/max(np.linalg.norm(delta), 1.e-12))
        return cv2.Rodrigues(self.offset)[0] @ R_GI

    def fraction(self, rotation):
        """Estimate displacement and current depth in units of reference depth.

        Reuse the bidirectional thumbnail matches. After removing rotation,
        p - b = d_xy - b*d_z for a common effective depth. Require spread,
        overlap and a small residual even when a homography was accepted.
        """
        if self.pair is None:
            return None
        p, q = self.pair
        if len(p) < max(24, .5*len(self.points)):
            return None
        rot = self.reference_GC.T @ rotation @ self.ic
        if rot[2, 2] < .9:
            return None
        focal = self.K.diagonal()[:2]
        xy = (p-self.K[:2, 2])/focal
        uv = (q-self.K[:2, 2])/focal
        ray = uv @ rot[:, :2].T + rot[:, 2]
        if ray[:, 2].min() < .5:
            return None
        b = ray[:, :2]/ray[:, 2, None]
        center = b.mean(axis=0)
        c = b-center
        if np.linalg.eigvalsh(c.T @ c)[0] < .07**2*len(b):
            return None
        diff = xy-b
        dz = -np.sum(c*diff)/np.sum(c*c)
        d = np.r_[diff.mean(0)+center*dz, dz]
        err = np.linalg.norm(diff-d[:2]+b*dz, axis=1)
        if np.median(err) > .01 or np.count_nonzero(err < .02) < .7*len(b) or d @ d > .35**2:
            return None
        # A consistent homography resolves the pitch/translation ambiguity
        # locally. Never apply this pitch estimate to the published attitude.
        if self.consistent:
            plane = np.array([0., 0., 1.]) - self._relative.T @ self._ray
            if np.linalg.norm(plane-d) < .08 and plane @ plane <= .35**2:
                d = plane
        return self.reference_GC @ d, (1.-dz)/rot[2, 2]

    def displacement(self, R_GI, depth, limits):
        """Camera displacement in world axes from a fresh frontal plane match.

        With reference normal n and current camera rotation C, H's calibrated
        third column is C.T @ (n - displacement / reference_depth). The current
        optical-axis depth intersects the same plane at n.T @ (p + depth*Cz).
        """
        if not self.consistent or self._ray is None or not limits.min_depth_m <= depth <= limits.max_depth_m:
            return None
        normal = self.reference_GC[:, 2]
        camera = R_GI @ self.ic
        fraction = normal - camera @ self._ray
        cosine = normal @ camera[:, 2]
        # A tilted or distant revisit is outside the local plane model.
        if cosine < .9 or fraction @ fraction > .35**2:
            return None
        reference_depth = depth * cosine / (1. - normal @ fraction)
        if not limits.min_depth_m <= reference_depth <= limits.max_depth_m:
            return None
        return reference_depth * fraction, reference_depth
