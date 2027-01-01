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


def solve_dlt(poses, obs_norm, *, rank_check=False):
    """Direct Linear Transform triangulation."""
    if len(poses) < 2:
        return None
    A_np = dlt_matrix(poses, obs_norm)
    try:
        _, s, Vt = np.linalg.svd(A_np, full_matrices=False)
    except np.linalg.LinAlgError:
        return None
    # Homogeneous DLT has one null direction even for perfect geometry.
    # In the bounded profile condition the three constrained directions.
    smallest = s[-2] if rank_check else s[-1]
    if smallest < 1e-10 or s[0] / smallest > 1e5:
        return None

    X_h = Vt[-1]
    if abs(X_h[3]) < 1e-9:
        return None
    return (X_h[:3] / X_h[3]).astype(np.float64)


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

        rotations = np.asarray([r for r, _ in poses]).transpose(0, 2, 1)
        centers = np.asarray([c for _, c in poses])
        _, world, _ = self.triangulate_tracks(
            rotations, centers, np.asarray(observations)[None], min_parallax_deg, max_reproj_error)
        return world[0] if len(world) else None

    @staticmethod
    def triangulate_tracks(rotations, centers, observations,
                           min_parallax_deg=2., max_reproj_error=.05, *, audit=None):
        """DLT for tracks sharing world-to-camera rotations.

        Observations are (tracks, views, 2) in normalized coordinates.
        Return source indices, world points and per-view camera points.
        Filter each track before SVD so static cohorts cost only a ray test.
        """
        count, views, _ = observations.shape
        rays = np.ones((count, views, 3))
        rays[..., :2] = observations
        rays /= np.linalg.norm(rays, axis=2, keepdims=True)
        bearings = (rotations.swapaxes(1, 2) @ rays[..., None])[..., 0]
        cosine = np.min(bearings @ bearings.swapaxes(1, 2), axis=(1, 2))
        keep = np.flatnonzero(np.degrees(np.arccos(np.clip(cosine, -1., 1.))) >= min_parallax_deg)
        if audit is not None:
            audit['visible'] += count
            audit['parallax'] += len(keep)
        if not len(keep):
            return keep, np.empty((0, 3)), np.empty((0, views, 3))
        projection = np.concatenate((rotations, -(rotations @ centers[..., None])), axis=2)
        A = observations[keep, :, :, None] * projection[:, 2:3] - projection[:, :2]
        _, _, vt = np.linalg.svd(A.reshape(len(keep), -1, 4), full_matrices=False)
        points = vt[:, -1]
        finite = np.abs(points[:, 3]) >= 1e-8
        keep = keep[finite]
        world = points[finite, :3] / points[finite, 3:]
        xyz = (rotations @ (world[:, None] - centers)[..., None])[..., 0]
        xyz_all_z = xyz[..., 2]
        front = (xyz_all_z >= .1).all(axis=1)
        keep, xyz = keep[front], xyz[front]
        residual = xyz[..., :2] / xyz[..., 2:] - observations[keep]
        good = (np.sum(residual**2, axis=2) <= max_reproj_error**2).all(axis=1)
        if audit is not None:
            audit['finite'] += len(world)
            audit['positive_depth'] += int((xyz_all_z > 0).all(axis=1).sum())
            audit['in_front'] += len(keep)
            audit['reprojection'] += int(good.sum())
        return keep[good], world[front][good], xyz[good]
