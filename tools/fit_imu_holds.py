"""Compare static accelerometer models on separate fit and validation holds.

Input vectors are means in the /imu frame, in m/s². One row per pose keeps
long recordings from dominating. This diagnostic never writes launch config.
"""
import argparse
import csv
import json

import numpy as np
from scipy.optimize import least_squares


def read_holds(path):
    groups = {'fit': [], 'test': []}
    with open(path, newline='') as stream:
        for row in csv.DictReader(stream):
            if not (int(row['n']) >= 100 and 0 < float(row['max_dt_ms']) <= 50
                    and 0 <= float(row['scatter']) <= .10
                    and 0 <= float(row['max_rate']) <= .10):
                raise ValueError(f"Unstable or incomplete pose {row['pose']}")
            groups[row['role']].append([float(row[k]) for k in ('ax', 'ay', 'az')])
    return np.array(groups['fit']), np.array(groups['test'])


def compare(fit, test, g=9.81):
    if not np.isfinite(g) or g <= 0:
        raise ValueError('Invalid gravity')
    for data, count in [(fit, 6), (test, 1)]:
        if (data.ndim != 2 or data.shape[1] != 3 or len(data) < count
                or not np.isfinite(data).all()):
            raise ValueError('Need six fit poses and independent validation data')
    if np.linalg.matrix_rank(fit - fit.mean(axis=0)) < 3:
        raise ValueError('Need noncoplanar gravity vectors')
    report = {'both_signs_each_axis': bool(((fit.min(0) < 0) & (fit.max(0) > 0)).all())}
    for name, offsets, gains in [('unchanged', 0, 0), ('gain', 0, 1),
                                 ('sphere', 3, 1), ('diagonal', 3, 3)]:
        def unpack(x):
            return (x[:3] * g if offsets else np.zeros(3),
                    np.broadcast_to(x[offsets:] if gains else 1., (3,)))

        def residual(x, data):
            b, s = unpack(x)
            return np.linalg.norm((data - b) * s, axis=1) - g

        x = np.r_[np.zeros(offsets), np.ones(gains)]
        values = {}
        if x.size:
            # Dimensionless parameters prevent a choice of units from
            # arbitrarily rescaling the Jacobian condition number.
            result = least_squares(residual, x, args=(fit,),
                                   bounds=(np.r_[np.full(offsets, -.3), np.full(gains, .7)],
                                           np.r_[np.full(offsets, .3), np.full(gains, 1.3)]))
            if not result.success or result.active_mask.any():
                raise ValueError(f'{name} fit failed or reached a bound')
            x = result.x
            condition = float(np.linalg.cond(result.jac))
            values['condition'] = condition if np.isfinite(condition) else None
        b, s = unpack(x)
        values.update(offset_mps2=b.tolist(), gain=s.tolist(),
                      train_rms=float(np.mean(residual(x, fit)**2)**.5),
                      test_rms=float(np.mean(residual(x, test)**2)**.5))
        report[name] = values
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv')
    parser.add_argument('--gravity', type=float, default=9.81)
    args = parser.parse_args()
    print(json.dumps(compare(*read_holds(args.csv), g=args.gravity), indent=2, allow_nan=False))
