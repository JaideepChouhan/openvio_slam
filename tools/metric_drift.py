"""Measure metric drift, including horizontal and vertical errors, on shared board views."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

if __package__:
    from .calibrate_rig import poses
    from .estimate_time_offset import bag_messages
else:
    from calibrate_rig import poses
    from estimate_time_offset import bag_messages


def errors(stamps, wc, board, traces, ic, arm):
    """Use one rigid alignment at startup. Never estimate a scale factor."""
    mask = np.ones(len(stamps), dtype=bool)
    for ts, x in traces.values():
        if (ts.ndim != 1 or x.ndim != 2 or x.shape[1] < 10 or len(ts) != len(x)
                or not np.isfinite(x).all() or np.any(np.diff(ts) <= 0)):
            raise ValueError('Invalid trajectory or unordered timestamps')
        mask &= np.isin(stamps, ts)
    t = stamps[mask]
    if len(t) < 40 or np.any(np.diff(t) <= 0):
        raise ValueError('Need at least 40 ordered common poses')
    start = t-t[0] < 500_000_000
    end = t[-1]-t < 500_000_000
    if min(start.sum(), end.sum()) < 3 or np.any(start & end):
        raise ValueError('Insufficient endpoint coverage')
    wc = wc[mask]
    pc = -wc.apply(board[mask])
    result = {}
    for name, (ts, x) in traces.items():
        states = x[np.searchsorted(ts, t)]
        gi = Rotation.from_quat(states[:, [7, 8, 9, 6]])
        gc = gi*ic
        # Express board-derived displacements in the gravity-aligned VIO
        # frame, so vertical error is along G's Z and not the board normal.
        gw = (gc[start]*wc[start].inv()).mean()
        estimate = states[:, :3]+gi.apply(arm)
        err = estimate-estimate[start].mean(0)-gw.apply(pc-pc[start].mean(0))
        mse = np.mean(err**2, axis=0)
        angle = np.degrees((gc.inv()*gw*wc).magnitude())
        result[name] = dict(rms_m=float(np.sqrt(mse.sum())),
                            horizontal_rms_m=float(np.sqrt(mse[:2].sum())),
                            vertical_rms_m=float(np.sqrt(mse[2])),
                            end_m=float(np.linalg.norm(err[end].mean(0))),
                            rms_deg=float(np.mean(angle**2)**.5))
    return dict(common=len(t), span_s=float((t[-1]-t[0])*1e-9), traces=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', type=Path, help='calibrate_rig.py extract output')
    parser.add_argument('mount', type=Path, help='Common reference extrinsic YAML')
    parser.add_argument('traces', type=Path, nargs='+', help='benchmark_vio.py outputs')
    parser.add_argument('--bag', help='Original MCAP directory for caches without epoch_ns')
    args = parser.parse_args()
    mount = yaml.safe_load(args.mount.read_text())['extrinsic']
    ic = Rotation.from_matrix(mount['R_IC'])
    arm = np.asarray(mount['p_IC'], dtype=float)
    if arm.shape != (3,) or not np.isfinite(arm).all():
        parser.error('Expected finite IMU-frame arm in metres')
    with np.load(args.cache, allow_pickle=False) as data:
        if 'epoch_ns' in data:
            epoch = int(data['epoch_ns'])
        elif args.bag:
            from sensor_msgs.msg import Imu
            epoch = next(bag_messages(args.bag, {'/imu': Imu}))[1]
        else:
            parser.error('Provide --bag for this cache')
        t, wc, board, _ = poses(data, data['k'], data['d'])
    traces = {}
    for path in args.traces:
        with np.load(path, allow_pickle=False) as z:
            traces[str(path)] = z['image_ns'], z['states']
    stamps = epoch+np.rint(t*1e9).astype(np.int64)
    print(json.dumps(errors(stamps, wc, board, traces, ic, arm), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
