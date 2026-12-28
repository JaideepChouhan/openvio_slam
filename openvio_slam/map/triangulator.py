"""
map/triangulator.py
===================
3D point triangulation from multiple views using DLT.

Working in normalized coordinates (no K needed).
"""

import numpy as np
from typing import List, Tuple, Optional


def dlt_matrix(poses, observations):
    """Stack u P3 - P1 and v P3 - P2 for every camera in a track."""
    count = len(poses)
    projection = np.empty((count, 3, 4))
    rotation = projection[:, :, :3]
    rotation[:] = np.asarray([r for r, _ in poses]).transpose(0, 2, 1)
    centers = np.asarray([c for _, c in poses])
    projection[:, :, 3:] = -(rotation @ centers[:, :, None])
    xy = np.asarray(observations).reshape(count, 2, 1)
    return (xy * projection[:, 2:3] - projection[:, :2]).reshape(-1, 4)


class Triangulator:

    def triangulate_dlt(
        self,
        poses: List[Tuple[np.ndarray, np.ndarray]],
        observations: List[np.ndarray],
        min_parallax_deg: float = 2.0,
        max_reproj_error: float = 0.05,
    ) -> Optional[np.ndarray]:
        """
        Triangulate a 3D point from multiple observations.

        Args:
            poses:        list of (R_GC, p_GC)
            observations: list of (x_n, y_n) normalized image coordinates

        Returns:
            p3d: shape (3,) or None if failed
        """
        assert len(poses) == len(observations) >= 2

        n = len(poses)

        # The largest bearing angle corresponds to the smallest dot product.
        rays = np.ones((n, 3))
        rays[:, :2] = observations
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        rotations = np.asarray([rotation for rotation, _ in poses])
        bearings = (rotations @ rays[..., None])[..., 0]
        min_cosine = np.min(bearings @ bearings.T)
        if np.degrees(np.arccos(np.clip(min_cosine, -1., 1.))) < min_parallax_deg:
            return None

        A = dlt_matrix(poses, observations)
        _, _, Vt = np.linalg.svd(A, full_matrices=False)
        X_homog = Vt[-1]

        if abs(X_homog[3]) < 1e-8:
            return None

        p3d = X_homog[:3] / X_homog[3]

        centers = np.asarray([center for _, center in poses])
        xyz = (rotations.transpose(0, 2, 1) @ (p3d - centers)[:, :, None])[:, :, 0]
        if np.any(xyz[:, 2] < 0.1):
            return None
        residual = xyz[:, :2] / xyz[:, 2:] - observations
        if np.any(np.sum(residual**2, axis=1) > max_reproj_error**2):
            return None
        return p3d
