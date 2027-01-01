"""Compare IMU–flow disagreement with gravity leakage from relative tilt drift."""
from scipy.spatial.transform import Rotation
import numpy as np


def compare(rows, stamps, wc, board, offset_ns, interval, segment=1):
    """Match corrected audit times to raw images, without interpolating poses.

    The board gives an optical-axis depth proxy. This assumes a dominant
    near-frontal plane. Fit one small rotation rate over a short interval.
    """
    lo, hi = interval
    lookup = {int(t) + offset_ns: i for i, t in enumerate(stamps)}
    matched = [(row, lookup[int(row['ns'])]) for row in rows
               if int(row['segment']) == segment and lo <= float(row['time_s']) <= hi
               and int(row['ns']) in lookup]
    if len(matched) < 3:
        raise ValueError('Need three matching poses. Check time shift, interval and segment.')
    rows, idx = zip(*matched)
    t = np.array([float(row['time_s']) for row in rows])
    if np.any(np.diff(t) <= 0):
        raise ValueError('Expected strictly increasing audit times')
    rc = np.array([[float(row[f'camera_R{i}']) for i in range(9)]
                   for row in rows]).reshape(-1, 3, 3)
    ref = wc[list(idx)]
    relative = Rotation.from_matrix(rc) * ref.inv()
    slope = np.polyfit(t, (relative * relative[len(t)//2].inv()).as_rotvec(), 1)[0]
    gravity = np.array([float(rows[0][f'up_{a}_mps2']) for a in 'xyz'])
    predicted = np.cross(slope, gravity)

    plane_z = ref.apply(board[list(idx)])[:, 2]
    normal_z = ref.as_matrix()[:, 2, 2]
    keep = [i for i, row in enumerate(rows) if row['k_s2']
            and abs(normal_z[i]) > 1e-8 and plane_z[i]/normal_z[i] > 0]
    if len(keep) < 2:
        raise ValueError('Need at least two matched three-block changes')

    def columns(*fields):
        return np.array([[float(rows[i][key]) for key in fields] for i in keep])

    k = columns('k_s2')
    scale = (plane_z[keep]/normal_z[keep])[:, None] / columns('relative_depth')
    residual = (columns(*(f'imu_{a}_mps' for a in 'xyz')) -
                scale * columns(*(f'flow_{a}_per_s' for a in 'xyz')))
    fitted = (k.T @ residual).ravel() / np.sum(k*k)

    def rms(v):
        return float(1000*np.sqrt(np.mean(np.sum(v*v, axis=1))))

    return dict(poses=len(rows), changes=len(keep),
                predicted_camera_mmps3=(1000*rc[0].T @ predicted).tolist(),
                fitted_camera_mmps3=(1000*rc[0].T @ fitted).tolist(),
                raw_rms_mmps=rms(residual), predicted_rms_mmps=rms(residual-k*predicted),
                fitted_rms_mmps=rms(residual-k*fitted))
