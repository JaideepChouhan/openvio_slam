"""Summarize a bounded replay and optionally check sparse optical depth on a board."""
import sys
from pathlib import Path
import argparse
import csv
import json

import numpy as np
import yaml

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


from tools.calibrate_rig import poses
from tools.estimate_time_offset import bag_messages


def board_depth(samples, k, wc, board, half_extent):
    """Intersect rectified feature rays with the corresponding PnP planes."""
    rays = np.column_stack(((samples[:, 0]-k[0, 2])/k[0, 0],
                            (samples[:, 1]-k[1, 2])/k[1, 1], np.ones(len(samples))))
    normals = wc.inv().apply([0., 0., 1.])
    denom = (normals*rays).sum(1)
    z = np.divide((normals*board).sum(1), denom, out=np.zeros(len(samples)),
                  where=np.abs(denom) > 1e-8)
    xy = wc.apply(z[:, None]*rays-board)[:, :2]
    keep = (z > 0) & (np.abs(xy) <= half_extent).all(axis=1)
    return z[keep], samples[keep, 2]


def compare_poses(trace, stamps, wc, board, half_extent):
    """Solve the same admitted rays with checkerboard-derived camera poses.

    All observations must have an exact image match. Do not interpolate across
    a missing corner detection or remove rays to make the new solve pass.
    """
    from openvio_slam.map.triangulator import solve_dlt

    samples = trace['map_uv_depth_views']
    counts = samples[:, 3].astype(int)
    rays, times = trace['map_rays'], trace['map_ray_ns']
    initial = trace['map_initial_depth']
    if (len(rays) != counts.sum() or len(times) != len(rays) or len(initial) != len(samples)
            or (counts < 2).any() or (np.diff(stamps) <= 0).any()):
        raise ValueError("Invalid map observation or board timeline")
    # solvePnP reports the board origin in camera axes. wc is camera-to-board.
    centers = -wc.apply(board)
    rotations = wc.as_matrix()
    matches = np.searchsorted(stamps, times)
    missing = outside = failed = 0
    errors = []
    start = 0
    for i, count in enumerate(counts):
        rows = slice(start, start+count)
        start += count
        t, idx, xy = times[rows], matches[rows], rays[rows]
        if t[0] != trace['map_image_ns'][i] or (np.diff(t) <= 0).any():
            raise ValueError("Unordered or misaligned track timestamps")
        if idx[-1] >= len(stamps) or not np.array_equal(stamps[idx], t):
            missing += 1
            continue

        r, c = rotations[idx], centers[idx]
        ray = r[0] @ np.array([*xy[0], 1.])
        # Intersection with the board's z=0 plane in the first camera.
        depth = -c[0, 2]/ray[2] if abs(ray[2]) > 1e-8 else 0.
        if depth <= 0 or (np.abs((c[0]+depth*ray)[:2]) > half_extent).any():
            outside += 1
            continue
        point = solve_dlt(list(zip(r, c)), xy, rank_check=True)
        if point is None or not np.isfinite(point).all() or ((point-c)*r[:, :, 2]).sum(1).min() <= 0:
            failed += 1
            continue
        alternative = r[0, :, 2] @ (point-c[0])
        errors.append(np.abs(np.array([initial[i], samples[i, 2], alternative])/depth-1)*100)
    result = dict(tracks=len(errors), incomplete=missing, outside_board=outside, failed=failed)
    if errors:
        for name, column in zip(('initial', 'revised', 'checkerboard'), np.asarray(errors).T):
            result[name+'_abs_pct_p50_p90'] = np.percentile(column, [50, 90]).tolist()
    return result


def score(trace, cache, bag, *, audit_csv=None, rig_yaml=None, interval=None, segment=1):
    with np.load(cache, allow_pickle=False) as data:
        if 'epoch_ns' in data:
            epoch = int(data['epoch_ns'])
        elif bag:
            from sensor_msgs.msg import Imu
            epoch = next(bag_messages(bag, {'/imu': Imu}))[1]
        else:
            raise ValueError('Provide --bag for older board caches')
        k = data['k']
        t, wc, board, px = poses(data, k, data['d'])
        half_extent = np.max(np.abs(data['obj'][:, :2]), axis=0)
    stamps = epoch + np.rint(t*1e9).astype(np.int64)
    matched = np.isin(trace['map_image_ns'], stamps)
    idx = np.searchsorted(stamps, trace['map_image_ns'][matched])
    result = dict(matched=len(idx), board_points=0, median_pnp_px=float(np.median(px)))
    if audit_csv:
        from tools.benchmarking.scale_residual import compare
        offset_ns = round(yaml.safe_load(rig_yaml.read_text())['camera_time_offset_ms'] * 1e6)
        with audit_csv.open(newline='') as stream:
            result['scale_residual'] = compare(csv.DictReader(stream), stamps, wc, board,
                                               offset_ns, interval, segment)
    if "map_ray_ns" in trace:
        result["pose_comparison"] = compare_poses(trace, stamps, wc, board, half_extent)
    if not len(idx):
        return result
    z, estimate = board_depth(trace['map_uv_depth_views'][matched], k, wc[idx],
                              board[idx], half_extent)
    if len(z):
        err = np.abs(estimate/z-1)*100
        result.update(board_points=len(z), reference_range_m=[float(z.min()), float(z.max())],
                      median_ratio=float(np.median(estimate/z)),
                      abs_pct_p50_p90=np.percentile(err, [50, 90]).tolist())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace')
    parser.add_argument('--cache')
    parser.add_argument('--bag')
    parser.add_argument('--audit-csv', type=Path, help='Matching scale_audit.py output')
    parser.add_argument('--rig-yaml', type=Path, help='Camera time shift used for this audit')
    parser.add_argument('--interval', type=float, nargs=2, metavar=('FROM', 'TO'),
                        help='Short interval in audit seconds for the tilt drift check')
    parser.add_argument('--segment', type=int, default=1)
    args = parser.parse_args()
    if args.audit_csv and not (args.cache and args.rig_yaml and args.interval):
        parser.error('--audit-csv needs --cache, --rig-yaml and --interval')
    with np.load(args.trace, allow_pickle=False) as trace:
        tracks, ns = trace['active_tracks'], trace['image_ns']
        result = dict(hz=float((len(ns)-1)*1e9/np.ptp(ns)),
                      tracks_p10_p50_peak=np.percentile(tracks, [10, 50, 100]).tolist(),
                      pct_at_least_15=float(100*np.mean(tracks >= 15)),
                      admissions=len(trace['map_image_ns']))
        if args.cache:
            result['depth'] = score(trace, args.cache, args.bag, audit_csv=args.audit_csv,
                                    rig_yaml=args.rig_yaml, interval=args.interval, segment=args.segment)
        print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
