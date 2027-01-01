"""Score independent planar objects against depth at a measured starting pose."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import cv2


def plane_depth(samples, intrinsics, camera_to_board, board, ref_rotation, ref_board,
                polygon, depth_m, inset_px=6.):
    """Return a membership mask and optical Z at each sample's original pose.

    polygon is the face outline in rectified pixels in the reference image.
    The measured face is treated as parallel to the reference image plane.
    The camera poses are from an external stationary target. Estimated map
    depths do not enter the reference or the decision to include a point.
    """
    keep, z, _ = project_face(samples, intrinsics, camera_to_board, board, ref_rotation,
                              ref_board, polygon, depth_m, inset_px)
    return keep, z


def project_face(samples, intrinsics, camera_to_board, board, ref_rotation, ref_board,
                 polygon, depth_m, inset_px):
    """Intersect first-view rays and retain their pixels in the reference view."""
    k = np.asarray(intrinsics)
    polygon = np.asarray(polygon, dtype=np.float32)
    if (not np.isfinite(depth_m) or depth_m <= 0 or inset_px < 0 or
            polygon.shape != (4, 2) or not cv2.isContourConvex(polygon)):
        raise ValueError('Expected positive distance and four ordered face corners')
    rays = np.column_stack((samples[:, :2], np.ones(len(samples)))) @ np.linalg.inv(k).T
    # Express each incoming ray and camera center in reference camera axes.
    relative = ref_rotation.inv() * camera_to_board
    origin = ref_board - relative.apply(board)
    direction = relative.apply(rays)
    z = np.divide(depth_m-origin[:, 2], direction[:, 2], out=np.zeros(len(rays)),
                  where=direction[:, 2] > 1e-6)
    p = (origin + z[:, None]*direction) @ k.T
    pixels = p[:, :2]/depth_m
    keep = np.array([d > 0 and cv2.pointPolygonTest(polygon, tuple(xy), True) >= inset_px
                     for d, xy in zip(z, pixels)], dtype=bool)
    return keep, z, pixels


def face_grid(pixels, polygon):
    """Count samples in a fixed 4 by 4 face grid, independent of estimated depth."""
    if not len(pixels):
        return np.zeros((4, 4), dtype=int)
    corners = np.float32([[0, 0], [4, 0], [4, 4], [0, 4]])
    transform = cv2.getPerspectiveTransform(np.float32(polygon), corners)
    xy = cv2.perspectiveTransform(np.asarray(pixels, float).reshape(-1, 1, 2), transform)
    col, row = np.clip(np.floor(xy[:, 0]).astype(int), 0, 3).T
    return np.bincount(4*row + col, minlength=16).reshape(4, 4)


def metrics(z, estimate):
    if not len(z):
        return dict(n=0)
    pct = 100*(estimate/z-1)
    return dict(n=len(z), median_estimate_m=float(np.median(estimate)),
                median_reference_m=float(np.median(z)),
                signed_median_pct=float(np.median(pct)),
                absolute_pct_p50_p90=np.percentile(abs(pct), [50, 90]).tolist())


def score(trace, stamps, wc, board, k, reference_ns, polygon, depth_m, inset_px):
    """Use only exact board timestamps. Count absent reference data explicitly."""
    stamps = np.asarray(stamps)
    if np.any(np.diff(stamps) <= 0):
        raise ValueError('Board timestamps must be strictly increasing')
    ref = np.searchsorted(stamps, reference_ns)
    if ref == len(stamps) or stamps[ref] != reference_ns:
        raise ValueError('Missing pose at measured reference image')
    ns = trace['map_image_ns']
    matched = np.isin(ns, stamps)
    idx = np.searchsorted(stamps, ns[matched])
    samples = trace['map_uv_depth_views'][matched]
    keep = np.zeros(len(idx), dtype=bool)
    truth = np.empty(0)
    pixels = np.empty((0, 2))
    if len(idx):
        keep, truth, pixels = project_face(samples, k, wc[idx], board[idx], wc[ref], board[ref],
                                           polygon, depth_m, inset_px)
    grid = face_grid(pixels[keep], polygon)
    return dict(admitted=len(ns), unmatched=int((~matched).sum()),
                reference_ns=int(reference_ns), distance_m=depth_m, inset_px=inset_px,
                face_grid=grid.tolist(), occupied_cells=int(np.count_nonzero(grid)),
                initial=metrics(truth[keep], trace['map_initial_depth'][matched][keep]),
                revised=metrics(truth[keep], samples[keep, 2]))


def main():
    if not __package__:
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools.calibrate_rig import poses
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path, help='Map trace with raw image stamps')
    parser.add_argument('cache', type=Path, help='Board corners from calibrate_rig.py extract')
    parser.add_argument('face', type=Path, help='JSON with reference_ns, corners and depth_m')
    parser.add_argument('--inset-px', type=float, default=6.)
    parser.add_argument('--bag', help='Original bag for caches without epoch_ns')
    args = parser.parse_args()
    face = json.loads(args.face.read_text())
    with np.load(args.cache, allow_pickle=False) as data:
        if 'epoch_ns' in data:
            epoch = int(data['epoch_ns'])
        elif args.bag:
            from sensor_msgs.msg import Imu
            from tools.estimate_time_offset import bag_messages
            epoch = next(bag_messages(args.bag, {'/imu': Imu}))[1]
        else:
            parser.error('Provide --bag for a cache without epoch_ns')
        k = data['k']
        t, wc, board, _ = poses(data, k, data['d'])
    stamps = epoch + np.rint(t*1e9).astype(np.int64)
    with np.load(args.trace, allow_pickle=False) as trace:
        result = score(trace, stamps, wc, board, k, face['reference_ns'],
                       face['corners'], face['depth_m'], args.inset_px)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
