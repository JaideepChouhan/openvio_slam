"""
tests/unit/test_triangulation.py
============================
Tests for the DLT triangulator.
Run: python3 -m pytest tests/unit/test_triangulation.py -v
"""
import numpy as np
import pytest
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..'))

from openvio_slam.map.triangulator import Triangulator
from openvio_slam.utils.so3 import exp_map


class TestTriangulator:
    def setup_method(self):
        self.tri = Triangulator()

    def _obs(self, R_GC, p_GC, p3d):
        p_cam = R_GC.T @ (p3d - p_GC)
        return p_cam[:2] / p_cam[2]

    def test_basic_two_views(self):
        p3d = np.array([1.0, 0.5, 3.0])
        R1, t1 = np.eye(3), np.zeros(3)
        R2, t2 = np.eye(3), np.array([0.5, 0, 0])
        result = self.tri.triangulate_dlt(
            [(R1,t1),(R2,t2)], [self._obs(R1,t1,p3d), self._obs(R2,t2,p3d)],
            min_parallax_deg=2.0)
        assert result is not None
        assert np.allclose(result, p3d, atol=1e-6), f"{result} vs {p3d}"

    def test_rejects_insufficient_parallax(self):
        p3d = np.array([0., 0., 10.])
        R1, t1 = np.eye(3), np.zeros(3)
        R2, t2 = np.eye(3), np.array([0.001, 0, 0])
        result = self.tri.triangulate_dlt(
            [(R1,t1),(R2,t2)], [self._obs(R1,t1,p3d), self._obs(R2,t2,p3d)],
            min_parallax_deg=5.0)
        assert result is None

    def test_multiple_views_accuracy(self):
        p3d = np.array([0.5, -0.3, 4.0])
        poses, obs = [], []
        for i in range(5):
            R = exp_map(np.array([0, i*0.2, 0]))
            t = np.array([i*0.3, 0., 0.])
            poses.append((R, t)); obs.append(self._obs(R, t, p3d))

        r2 = self.tri.triangulate_dlt(poses[:2], obs[:2], min_parallax_deg=2.0)
        r5 = self.tri.triangulate_dlt(poses,     obs,     min_parallax_deg=2.0)
        assert r2 is not None and r5 is not None
        assert np.linalg.norm(r5-p3d) <= np.linalg.norm(r2-p3d) + 1e-4

    def test_noisy_observations(self):
        p3d = np.array([0., 0., 3.0])
        R1, t1 = np.eye(3), np.zeros(3)
        R2, t2 = np.eye(3), np.array([0.3, 0, 0])
        np.random.seed(42)
        obs1 = self._obs(R1,t1,p3d) + np.random.randn(2)*0.002
        obs2 = self._obs(R2,t2,p3d) + np.random.randn(2)*0.002
        result = self.tri.triangulate_dlt(
            [(R1,t1),(R2,t2)], [obs1,obs2], min_parallax_deg=2.0, max_reproj_error=0.1)
        assert result is not None
        assert np.linalg.norm(result - p3d) < 0.1

    def test_intermediate_pose_supplies_parallax(self):
        point = np.array([.2, .1, 3.])
        poses = [(np.eye(3), np.array([x, 0., 0.])) for x in (0., .4, 0.)]
        obs = [self._obs(R, t, point) for R, t in poses]
        np.testing.assert_allclose(self.tri.triangulate_dlt(poses, obs), point)


def test_track_retirement_preserves_consumers():
    from openvio_slam.frontend.feature_manager import FeatureManager
    from openvio_slam.frontend.undistortion import PinholeCameraModel

    cam = PinholeCameraModel(dict(fx=500, fy=500, cx=320, cy=240))
    manager = FeatureManager({}, cam)
    pts = np.array([[100., 150.], [150., 200.]], dtype=np.float32)
    manager.process_frame(None, [], [], pts, np.zeros((2, 32)), 3)
    manager.process_frame(None, pts, [True, False], [], [], 3)
    assert len(manager._features) == 1
    retired, active = manager.process_frame(None, pts[:1], [True], [], [], 3)
    assert not active and not manager._features
    assert len(retired) == 1 and retired[0].n_observations == 3


def test_batched_dlt_matches_per_view_projection():
    from openvio_slam.map.triangulator import dlt_matrix
    from scipy.spatial.transform import Rotation
    rng = np.random.default_rng(18)
    for count in (2, 4, 12):
        poses = list(zip(Rotation.random(count, random_state=rng).as_matrix(),
                         rng.normal(size=(count, 3))))
        observations = rng.normal(size=(count, 2))
        expected = []
        for (rotation, center), (u, v) in zip(poses, observations):
            p = np.column_stack((rotation.T, -rotation.T @ center))
            expected.extend([u*p[2]-p[0], v*p[2]-p[1]])
        np.testing.assert_allclose(dlt_matrix(poses, observations), expected, atol=1e-14)
