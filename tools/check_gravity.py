"""Compare /imu accelerometer models on independent holds and board motions."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

if __package__:
    from .calibrate_rig import gyro_path, hand_eye, lever_system, poses, solve_lever
    from .fit_imu_holds import compare, read_holds
else:
    from calibrate_rig import gyro_path, hand_eye, lever_system, poses, solve_lever
    from fit_imu_holds import compare, read_holds


def models(train, test, publisher_gain, g):
    """Use a known upstream gain as a control for the joint sphere fit."""
    if not np.isfinite(publisher_gain) or publisher_gain <= 0:
        raise ValueError("Expected positive finite publisher gain")
    sphere = compare(train, test, g)['sphere']
    scale = 1 / publisher_gain
    fit = least_squares(lambda b: np.linalg.norm((train-b)*scale, axis=1)-g, np.zeros(3))
    if not fit.success:
        raise ValueError("Bias fit failed")
    zero = np.zeros(3)
    return {'published': (zero, 1.), 'firmware': (zero, scale),
            'fixed_gain_bias': (fit.x, scale),
            'sphere': (np.array(sphere['offset_mps2']), sphere['gain'][0])}


def score(data, profiles, arm, g):
    v, wc, board, _ = poses(data, data['k'], data['d'])
    t, imu = data['t'], data['imu']
    path, _ = gyro_path(t, imu)
    ic, shift, _ = hand_eye(t, path, v, wc)
    rest = t < t[0]+2
    results = {}
    for name, (b, gain) in profiles.items():
        accel = (imu[:, 3:]-b)*gain
        design, y = lever_system(t, path, accel, v, board, ic, shift)
        free = solve_lever(design, y, fixed=arm)
        # Predict gravity from startup only. No motion-fitted bias or gravity
        # enters this residual. The lever equation uses signed gravity.
        up = path[rest].apply(accel[rest]).mean(axis=0)
        magnitude = np.linalg.norm(up)
        if not np.isfinite(magnitude) or magnitude < 1:
            raise ValueError("Invalid startup force")
        prediction = np.r_[arm, np.zeros(3), -g*up/magnitude]
        residual = (design @ prediction - y).reshape(-1, 3)
        results[name] = dict(rest_mps2=float(magnitude),
                             fitted_gravity_mps2=free['gravity_norm'],
                             rms_delta_v_mps=float(np.mean((residual**2).sum(1))**.5),
                             windows=len(residual))
    return dict(offset_ms=1000*shift, models=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('holds', type=Path)
    parser.add_argument('caches', nargs='+', type=Path)
    parser.add_argument('--publisher-gain', type=float, required=True)
    parser.add_argument('--arm-mm', type=float, nargs=3, required=True, metavar=('X','Y','Z'))
    parser.add_argument('--gravity', type=float, default=9.81)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    arm = np.asarray(args.arm_mm)/1000
    if not np.isfinite(arm).all():
        parser.error('Expected finite lever arm')
    train, test = read_holds(args.holds)
    profiles = models(train, test, args.publisher_gain, args.gravity)
    holds = {}
    for name, (b, gain) in profiles.items():
        err = np.linalg.norm((test-b)*gain, axis=1)-args.gravity
        holds[name] = dict(offset_mps2=b.tolist(), gain=gain,
                           test_rms_mps2=float(np.mean(err**2)**.5))
    captures = {}
    for path in args.caches:
        with np.load(path, allow_pickle=False) as cache:
            captures[str(path)] = score(cache, profiles, arm, args.gravity)
    print(json.dumps(dict(holds=holds, captures=captures), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
