"""Offline comparison with and without features on a reference checkerboard."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import cv2
import numpy as np


def background_mask(cache, padding=16):
    """Project one extra square on each side of the inner-corner grid.

    Fit in rectified pixels. One convex hull over the entire clip keeps
    moving target coordinates out of the estimator. Never paint the image.
    """
    width, height = map(int, cache['size'])
    xy = cache['obj'][:, :2]
    low, high = xy.min(0), xy.max(0)
    pitch = np.array([np.diff(np.unique(axis)).min() for axis in xy.T])
    x0, y0 = low-pitch
    x1, y1 = high+pitch
    corners = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], np.float32)
    k, d = cache['k'], cache['d']
    pts = cache['points']
    if len(pts) != int(cache['frames']) or not len(pts):
        raise ValueError('Require board detection in every image for the exclusion replay')
    bounds = []
    for frame in pts:
        rect = cv2.undistortPoints(frame.reshape(-1, 1, 2).astype(float), k, d, P=k)
        h, _ = cv2.findHomography(xy, rect, 0)
        if h is None or not np.isfinite(h).all():
            raise ValueError('Unusable checkerboard homography')
        bounds.append(cv2.perspectiveTransform(corners[None], h)[0])
    hull = cv2.convexHull(np.concatenate(bounds))
    mask = np.full((height, width), 255, np.uint8)
    cv2.fillConvexPoly(mask, np.rint(hull).astype(np.int32), 0)
    return cv2.erode(mask, np.ones((2*padding+1,)*2, np.uint8))


def allowed(mask, points):
    inside = np.isfinite(points).all(1)
    ids = np.flatnonzero(inside)
    x, y = np.rint(points[ids]).astype(np.int64).T
    ok = (x >= 0) & (x < mask.shape[1]) & (y >= 0) & (y < mask.shape[0])
    inside[ids] = False
    inside[ids[ok]] = mask[y[ok], x[ok]] > 0
    return inside


def exclude_target(node, mask):
    """Restrict startup, normal tracks and the retirement pass on this node only."""
    detect = node._orb.detect_and_describe
    track = node._klt.track

    def detect_background(image, existing=None):
        combined = mask if existing is None else cv2.bitwise_and(mask, existing)
        pts, desc = detect(image, combined)
        keep = allowed(mask, pts)
        return pts[keep], desc[keep]

    def track_background(previous, current, points):
        pts, valid = track(previous, current, points)
        valid &= allowed(mask, pts) & allowed(mask, points)
        pts[~valid] = np.nan
        return pts, valid

    node._orb.detect_and_describe = detect_background
    node._klt.track = track_background


def run(args):
    # Match benchmark_vio.py's entry point, independent of installed node versions.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from tools import benchmark_vio as bv
    cv2.setNumThreads(1)
    bv.rclpy.init(args=['--ros-args', '--log-level', 'error',
                         '-p', f'slam_yaml:={args.slam.resolve(strict=True)}',
                         '-p', f'extrinsic_yaml:={args.mount.resolve(strict=True)}',
                         '-p', f'camera_time_offset_ms:={args.shift_ms}'])
    node = bv.OpenVIOSLAMNode()
    try:
        events = bv.load(node, args.bag, 250)
        area = 0.
        if args.exclude is not None:
            with np.load(args.exclude) as cache:
                mask = background_mask(cache)
                camera = node._camera_model
                if (mask.shape != (camera.height, camera.width)
                        or not np.allclose(camera.K, cache['k'])
                        or not np.allclose(camera.dist, cache['d'])):
                    raise ValueError('Use the board cache from this bag with its original camera')
            area = 1-np.count_nonzero(mask)/mask.size
            exclude_target(node, mask)
        elapsed = {}
        def measure(owner, key):
            original = getattr(owner, key)
            def timed(*a):
                start = time.thread_time_ns()
                result = original(*a)
                elapsed[key] = elapsed.get(key, 0) + time.thread_time_ns()-start
                return result
            setattr(owner, key, timed)
        # One private replay process. Restore the class method after profiling.
        from openvio_slam.estimator.visual_velocity import VisualVelocity
        original = VisualVelocity.integrate
        measure(VisualVelocity, 'integrate')
        measure(node, '_observe_velocity')
        try:
            data = bv.replay(node, events, round(args.shift_ms*1e6))
        finally:
            VisualVelocity.integrate = original
        if 'velocity_ns' not in data:
            raise ValueError('Enable visual_velocity with a non-placeholder mount')
        duration = (events[-1][0]-events[0][0])*1e-9
        print(json.dumps(dict(excluded_fraction=area, emitted=len(data['velocity_ns']),
                              observer_cpu_s=sum(elapsed.values())*1e-9,
                              observer_core_pct=sum(elapsed.values())*1e-7/duration)))
        np.savez(args.output, **data)
    finally:
        node.destroy_node()
        bv.rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--slam', type=Path, required=True)
    parser.add_argument('--mount', type=Path, required=True)
    parser.add_argument('--shift-ms', type=float, required=True)
    parser.add_argument('--exclude', type=Path, help='Board cache from this same capture')
    run(parser.parse_args())
