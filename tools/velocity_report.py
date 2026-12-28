"""Compare causal body velocities against matched checkerboard endpoints."""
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


def motion_support(time, windows, stamps, position):
    """Fraction of independently selected moving time with velocity output.

    Choose disjoint board intervals without looking at the observer. Reject
    long reference holes. Count only the actual intersection in nanoseconds.
    """
    i = np.searchsorted(stamps, time[0])
    moving = covered = 0
    cursor = 0
    while i < len(stamps):
        j = np.searchsorted(stamps, stamps[i]+700_000_000)
        if j == len(stamps) or stamps[j] > time[-1]:
            break
        gaps = np.flatnonzero(np.diff(stamps[i:j+1]) > 120_000_000)
        if gaps.size:
            i += int(gaps[0])+1
            continue
        start, end = stamps[i], stamps[j]
        if np.linalg.norm(position[j]-position[i]) > .03*(end-start)*1e-9:
            moving += end-start
            while cursor < len(windows) and windows[cursor, 1] <= start:
                cursor += 1
            for left, right in windows[cursor:]:
                if left >= end:
                    break
                covered += min(end, right)-max(start, left)
        i = j
    return dict(reference_motion_s=float(moving*1e-9),
                motion_coverage=float(covered/moving) if moving else None)


def score(trace, stamps, wc, board, ic, arm):
    """Align by original camera timestamp. Never rescale or extrapolate."""
    windows = trace['velocity_ns']
    time = trace['image_ns']
    states = trace['filter_states'] if 'filter_states' in trace else trace['states']
    if (len(time) < 2 or np.any(np.diff(time) <= 0) or np.any(np.diff(stamps) <= 0)
            or np.any(windows[:, 0] < time[0]) or np.any(windows[:, 1] > time[-1])
            or np.any(windows[:, 0] >= windows[:, 1])
            or np.any(windows[1:, 0] < windows[:-1, 1])):
        raise ValueError('Need ordered timestamps and disjoint velocity windows')
    keep = np.isin(windows, stamps).all(axis=1) & np.isin(windows, time).all(axis=1)
    result = dict(emitted=len(windows), matched=int(keep.sum()),
                  coverage=float(np.sum(windows[:, 1]-windows[:, 0])/(time[-1]-time[0])))
    wi = wc*ic.inv()
    position = -wc.apply(board) - wi.apply(arm)
    result.update(motion_support(time, windows, stamps, position))
    if len(windows):
        result['first_s'] = float((windows[0, 1]-time[0])*1e-9)
    if not keep.any():
        return result
    pairs = windows[keep]
    dt = (pairs[:, 1]-pairs[:, 0])[:, None]*1e-9
    lo, hi = np.searchsorted(stamps, pairs).T
    reference = wi[hi].inv().apply((position[hi]-position[lo])/dt)

    lo, hi = np.searchsorted(time, pairs).T
    increments = .5*(states[:-1, 3:6]+states[1:, 3:6])*np.diff(time)[:, None]*1e-9
    integral = np.vstack((np.zeros(3), np.cumsum(increments, axis=0)))
    gi = Rotation.from_quat(states[hi][:, [7, 8, 9, 6]])
    baseline = gi.inv().apply((integral[hi]-integral[lo])/dt)
    moving = np.linalg.norm(reference, axis=1) > .03
    result.update(moving=int(moving.sum()),
                  depth_quartiles_m=np.percentile(trace['depth_m'][keep], [25, 50, 75]).tolist())
    for name, prediction in [('msckf', baseline), ('observer', trace['visual_mps'][keep])]:
        error = np.sum((prediction-reference)**2, axis=1)
        metrics = dict(rmse_mps=float(np.sqrt(error.mean())))
        if moving.any():
            ref = reference[moving]
            # Gain combines speed scale with direction agreement. Report
            # both terms so a direction error isn't mistaken for a depth bias.
            pred = prediction[moving]
            ratio = float(np.linalg.norm(pred)/np.linalg.norm(ref))
            gain = float(np.sum(pred*ref)/np.sum(ref*ref))
            metrics.update(motion_rmse_mps=float(np.sqrt(error[moving].mean())),
                           gain=gain, speed_ratio=ratio,
                           alignment=gain/ratio if ratio else None)
        result[name] = metrics
    return result


def paired_windows(a, b):
    """Restrict both traces to identical original image endpoint pairs."""
    common = set(map(tuple, a['velocity_ns'])) & set(map(tuple, b['velocity_ns']))
    for trace in (a, b):
        keep = np.array([tuple(row) in common for row in trace['velocity_ns']], dtype=bool)
        result = {key: trace[key] for key in ('states', 'image_ns')}
        if 'filter_states' in trace:
            result['filter_states'] = trace['filter_states']
        for key in ('velocity_ns', 'visual_mps', 'depth_m'):
            result[key] = trace[key][keep]
        yield result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', type=Path)
    parser.add_argument('mount', type=Path)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--common-with', type=Path,
                        help='Score both traces only on exact common windows, primary first')
    parser.add_argument('--bag', help='Original MCAP directory for caches without epoch_ns')
    args = parser.parse_args()
    mount = yaml.safe_load(args.mount.read_text())['extrinsic']
    with np.load(args.cache) as data:
        if 'epoch_ns' in data:
            epoch = int(data['epoch_ns'])
        elif args.bag:
            from sensor_msgs.msg import Imu
            epoch = next(bag_messages(args.bag, {'/imu': Imu}))[1]
        else:
            parser.error('Provide --bag for this cache')
        t, wc, board, _ = poses(data, data['k'], data['d'])
    stamps = epoch + np.rint(t*1e9).astype(np.int64)
    reference = stamps, wc, board, Rotation.from_matrix(mount['R_IC']), np.asarray(mount['p_IC'])
    with np.load(args.trace) as trace:
        if args.common_with:
            with np.load(args.common_with) as other:
                result = [score(item, *reference) for item in paired_windows(trace, other)]
        else:
            result = score(trace, *reference)
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
