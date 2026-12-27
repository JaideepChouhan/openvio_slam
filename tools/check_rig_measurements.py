"""Cross-check offline rig fits against measured components of the lever arm.

Axes are IMU X forward, Y left and Z up. All runs are fit independently.
This sensitivity test never exports a calibration or changes live parameters.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

if __package__:
    from .calibrate_rig import gyro_path, hand_eye, lever_system, poses, solve_lever
else:
    from calibrate_rig import gyro_path, hand_eye, lever_system, poses, solve_lever


def check_axes(design, target, left_mm, up_mm, forward_mm=None):
    """Fit forward offset, bias and gravity while holding the other axes fixed."""
    yz = np.asarray([left_mm, up_mm], dtype=float) / 1000
    if not np.isfinite(yz).all():
        raise ValueError("Need finite signed offsets in mm")
    # Apply the same excitation checks and robust loss as the free fit.
    free = solve_lever(design, target)
    reduced = design[:, [0, 3, 4, 5, 6, 7, 8]]
    rhs = target - design[:, 1:3] @ yz
    start, _, rank, _ = np.linalg.lstsq(reduced, rhs, rcond=None)
    if rank != reduced.shape[1]:
        raise ValueError("Cannot separate forward offset, bias and gravity")
    result = least_squares(lambda x: reduced @ x - rhs, start, loss='soft_l1', f_scale=.015)
    if not result.success:
        raise ValueError("Constrained fit failed")
    errors = np.linalg.norm(result.fun.reshape(-1, 3), axis=1)
    arm = np.asarray(free["p_IC"])
    report = dict(free_mm=(1000*arm).tolist(), deviation_yz_mm=(1000*(arm[1:]-yz)).tolist(),
                constrained_x_mm=float(1000*result.x[0]),
                free_median_m_s=free["median_m_s"], constrained_median_m_s=float(np.median(errors)),
                free_gravity_m_s2=free["gravity_norm"],
                constrained_gravity_m_s2=float(np.linalg.norm(result.x[-3:])))
    if forward_mm is not None:
        if not np.isfinite(forward_mm):
            raise ValueError("Need finite signed offsets in mm")
        measured = np.r_[forward_mm / 1000, yz]
        fixed = solve_lever(design, target, fixed=measured)
        report.update(distance_to_measured_mm=float(1000*np.linalg.norm(arm-measured)),
                      measured_median_m_s=fixed["median_m_s"],
                      measured_gravity_m_s2=fixed["gravity_norm"])
    return report


def measure(data, left_mm, up_mm, forward_mm=None):
    v, wc, board, _ = poses(data, data['k'], data['d'])
    imu, t = data['imu'], data['t']
    path, _ = gyro_path(t, imu)
    ic, shift, _ = hand_eye(t, path, v, wc)
    a, y = lever_system(t, path, imu[:, 3:], v, board, ic, shift)
    return dict(source=str(data['source']), offset_ms=1000*shift,
                **check_axes(a, y, left_mm, up_mm, forward_mm))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('caches', nargs='+', type=Path, help='From calibrate_rig.py extract')
    parser.add_argument('--left-mm', type=float, required=True)
    parser.add_argument('--up-mm', type=float, required=True)
    parser.add_argument('--forward-mm', type=float, help='Optional third measurement, negative behind')
    args = parser.parse_args()
    cv2.setNumThreads(1)
    results = []
    for file in args.caches:
        with np.load(file, allow_pickle=False) as data:
            results.append(measure(data, args.left_mm, args.up_mm, args.forward_mm))
    print(json.dumps(dict(left_mm=args.left_mm, up_mm=args.up_mm,
                          forward_mm=args.forward_mm, results=results),
                     indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
