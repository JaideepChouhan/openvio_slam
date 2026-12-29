"""Summarize a bounded replay and optionally check sparse optical depth on a board."""
import sys
from pathlib import Path
import argparse
import json

import numpy as np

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


def score(trace, cache, bag):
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
    args = parser.parse_args()
    with np.load(args.trace, allow_pickle=False) as trace:
        tracks, ns = trace['active_tracks'], trace['image_ns']
        result = dict(hz=float((len(ns)-1)*1e9/np.ptp(ns)),
                      tracks_p10_p50_peak=np.percentile(tracks, [10, 50, 100]).tolist(),
                      pct_at_least_15=float(100*np.mean(tracks >= 15)),
                      admissions=len(trace['map_image_ns']))
        if args.cache:
            result['depth'] = score(trace, args.cache, args.bag)
        print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
