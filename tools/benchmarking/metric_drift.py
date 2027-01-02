"""Measure metric drift, including horizontal and vertical errors, on shared board views."""
import sys
import argparse
import json
from pathlib import Path

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from scipy.spatial.transform import Rotation
import yaml

from tools.calibrate_rig import poses
from tools.estimate_time_offset import bag_messages


def motion_errors(t, truth, states):
    """Score IMU displacement and integrated velocity on fixed common intervals.

    Use the same endpoint rule for all traces. A later pose correction is
    not a velocity measurement. Score those channels separately.
    """
    pairs = []
    i = 0
    while i < len(t):
        j = np.searchsorted(t, t[i]+700_000_000)
        if j == len(t):
            break
        if (np.diff(t[i:j+1]).max() <= 300_000_000 and
                np.linalg.norm(truth[j]-truth[i]) > .03*(t[j]-t[i])*1e-9):
            pairs.append((i, j))
        i = j
    result = dict(moving_windows=len(pairs))
    if not pairs:
        return result
    lo, hi = np.asarray(pairs).T
    dt = (t[hi]-t[lo])[:, None]*1.e-9
    ref = (truth[hi]-truth[lo])/dt
    # The flow velocity at image k describes (k-1, k]. Apply the same
    # right endpoint convention to the instantaneous filter baseline.
    delta = states[1:, 3:6]*np.diff(t)[:, None]*1.e-9
    integral = np.vstack((np.zeros(3), np.cumsum(delta, axis=0)))
    for name, values in [('pose', states[:, :3]), ('twist', integral)]:
        pred = (values[hi]-values[lo])/dt
        result[name] = dict(gain=float(np.sum(pred*ref)/np.sum(ref*ref)),
                            rmse_mps=float(np.sqrt(np.mean(np.sum((pred-ref)**2, axis=1)))))
    return result


def errors(stamps, wc, board, traces, ic, arm, *, motion=False, heading=False):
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
        if heading:
            world_error = (gc * (gw * wc).inv()).as_rotvec(degrees=True)
            result[name]['heading_rms_deg'] = float(np.mean(world_error[:, 2]**2)**.5)
        if motion:
            # Reference IMU origin in G, including the rotating lever arm.
            truth = gw.apply(pc - (wc*ic.inv()).apply(arm))
            result[name]['motion'] = motion_errors(t, truth, states)
    return dict(common=len(t), span_s=float((t[-1]-t[0])*1e-9), traces=result)


def frame_traces(run, local):
    """Score both ROS frames and isolate the heading registration.

    Historical replay files can include one initialization state before
    the first ROS publication. At initialization the frames coincide.
    """
    t = run['image_ns']
    stamps = local['image_ns']
    if not len(stamps) or len(t)-len(stamps) not in (0, 1) or not np.array_equal(
            t[-len(stamps):], stamps):
        raise ValueError('Local timestamps must match every published frame')
    sl = slice(-len(stamps), None)
    odom = run['states'].copy()
    odom[sl, :3] = local['position']
    odom[sl, 6:10] = local['quaternion']
    raw = run['filter_states'].copy()
    attitude = Rotation.from_quat(raw[sl][:, [7, 8, 9, 6]])
    undo = Rotation.from_euler('z', -local['heading_rad'])
    raw[sl, 6:10] = (undo * attitude).as_quat()[:, [3, 0, 1, 2]]
    return {'local': (t, odom), 'registered': (t, run['filter_states']),
            'unaligned_attitude_only': (t, raw)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', type=Path, help='calibrate_rig.py extract output')
    parser.add_argument('mount', type=Path, help='Common reference extrinsic YAML')
    parser.add_argument('traces', type=Path, nargs='+', help='benchmark_vio.py outputs')
    parser.add_argument('--bag', help='Original MCAP directory for caches without epoch_ns')
    parser.add_argument('--motion', action='store_true',
                        help='Compare pose and twist on shared moving intervals')
    parser.add_argument('--local', type=Path,
                        help='Local trace of the last replay. Also score filter heading.')
    args = parser.parse_args()
    if args.local and args.motion:
        parser.error('Local trace contains poses only, no velocity')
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
            if args.local:
                if path == args.traces[-1]:
                    with np.load(args.local, allow_pickle=False) as local:
                        traces.update(frame_traces(z, local))
                elif 'filter_states' in z:
                    traces[str(path) + '/filter'] = z['image_ns'], z['filter_states']
    stamps = epoch+np.rint(t*1e9).astype(np.int64)
    result = errors(stamps, wc, board, traces, ic, arm, motion=args.motion,
                    heading=bool(args.local))
    if args.local:
        # Only the rotation has been undone, so position here has no meaning.
        unaligned = result['traces']['unaligned_attitude_only']
        result['traces']['unaligned_attitude_only'] = {
            name: value for name, value in unaligned.items() if name.endswith('_deg')}
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
