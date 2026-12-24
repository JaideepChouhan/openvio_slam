"""Validate an opt-in complete rig profile before launching its consumers."""
from pathlib import Path

import numpy as np
import yaml


def load_rig(path):
    """Compatibility API for callers that only need the rig matrices and offset."""
    return load_profile(path)[:5]


def load_profile(path):
    """Return rotation, position, offset, K, distortion and calibrated (width, height)."""
    data = yaml.safe_load(Path(path).read_text())
    ext, camera = data["extrinsic"], data["camera"]
    rotation = np.array(ext["R_IC"], dtype=float)
    position = np.array(ext["p_IC"], dtype=float)
    k, d = np.array(camera["k"], dtype=float), np.array(camera["d"], dtype=float)
    ms = float(data["camera_time_offset_ms"])
    if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1.)):
        raise ValueError("R_IC must be a proper rotation")
    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError("p_IC must have three finite components in metres")
    if not np.isfinite(ms) or abs(ms) >= 500:
        raise ValueError("Camera correction outside VIO time buffer")
    size = camera.get("size")
    if (not isinstance(size, list) or len(size) != 2
            or any(type(n) is not int for n in size) or not 0 < size[1] < size[0]):
        raise ValueError("Expected landscape calibration dimensions [width, height]")
    if (k.shape != (3, 3) or not np.isfinite(k).all()
            or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] or k[1, 0]
            or min(k[0, 0], k[1, 1]) <= 0 or d.shape != (5,)
            or not np.isfinite(d).all()):
        raise ValueError("Expected zero-skew pinhole with five distortion coefficients")
    return rotation, position, ms, k, d, tuple(size)


def launch_parameters(path):
    from scipy.spatial.transform import Rotation

    r, p, ms, k, d, (width, height) = load_profile(path)
    angles = Rotation.from_matrix(r).as_euler("xyz")
    values = dict(zip(("cam_x", "cam_y", "cam_z", "cam_roll", "cam_pitch", "cam_yaw"),
                      np.r_[p, angles].tolist()))
    values.update(camera_time_offset_ms=ms, fx=k[0, 0], fy=k[1, 1], cx=k[0, 2],
                  cy=k[1, 2], calib_width=width, calib_height=height, rig_dist=d.tolist(),
                  rig_extrinsic=str(Path(path).resolve(strict=True)))
    return {key: str(val) for key, val in values.items()}
