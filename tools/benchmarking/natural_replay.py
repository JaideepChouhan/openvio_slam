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


def thin_images(events, hz):
    """Pick the first available image in each timestamp bin. Keep all IMU events."""
    if not np.isfinite(hz) or not 0 < hz <= 1000:
        raise ValueError('Expected a positive replay rate of at most 1000 Hz')
    start, last = None, -1
    for event in events:
        if event[1] == '/image':
            stamp = event[2][0]
            ns = stamp.sec*10**9 + stamp.nanosec
            if start is None:
                start = ns
            index = int((ns-start)*hz/1e9)
            if index <= last:
                continue
            last = index
        yield event


def trace_changes(observer_type, rows):
    """Audit completed triples for this process without updating the fit."""
    estimate = observer_type._estimate

    def traced(obs, start, ns, block):
        sample = estimate(obs, start, ns, block)
        if len(obs.blocks) == 3:
            a, b, c = obs.blocks
            x = c.flow-b.flow-(b.dt+c.dt)/(a.dt+b.dt)*(b.flow-a.flow)
            accepted = bool(obs.fit and obs.fit[-1][0] == ns)
            rows.append((ns, np.linalg.norm(x), accepted, obs.conflicts))
        return sample

    observer_type._estimate = traced
    return estimate


def activity_summary(events, data, shift_ns, rows):
    """Describe support in active IMU bins. No metric motion reference required."""
    first = int(data['image_ns'][0])
    time = (data['image_ns']-first)*1e-9
    windows = (data['velocity_ns']-first)*1e-9
    samples = []
    for _, topic, m in events:
        if topic == '/imu':
            t = m.header.stamp
            ns = t.sec*10**9+t.nanosec-first-shift_ns
            samples.append((ns*1e-9, *[getattr(v, axis) for v in
                            (m.angular_velocity, m.linear_acceleration) for axis in 'xyz']))
    imu = np.asarray(samples)
    rest = imu[imu[:, 0] < imu[0, 0]+1.7, 1:4]
    rates = np.linalg.norm(imu[:, 1:4]-rest.mean(axis=0), axis=1)
    active = []
    overlap = 0.
    for lo in np.arange(0., time[-1]-.5+1e-9, .5):
        ids = (imu[:, 0] >= lo) & (imu[:, 0] < lo+.5)
        if ids.any() and (np.max(rates[ids]) > .05
                          or np.linalg.norm(imu[ids, 4:].std(axis=0)) > .10):
            active.append(float(lo))
            overlap += np.maximum(0., np.minimum(lo+.5, windows[:, 1])
                                  - np.maximum(lo, windows[:, 0])).sum()
    result = dict(initialized_s=float(time[-1]),
                  coverage=float(np.diff(windows, axis=1).sum()/time[-1]) if time[-1] else None,
                  first_output_s=float(windows[0, 1]) if len(windows) else None,
                  active_s=len(active)*.5, active_covered_s=float(overlap))
    if active:
        result['first_active_s'] = active[0]
        result['last_active_end_s'] = active[-1]+.5
        end = result['first_output_s'] if len(windows) else time[-1]
        checks = [row for row in rows if active[0] <= (row[0]-first-shift_ns)*1e-9 <= end]
        result['startup_triples'] = len(checks)
        result['below_visual_gate'] = sum(int(row[1] <= .03) for row in checks)
        result['accepted_s'] = [(row[0]-first-shift_ns)*1e-9 for row in checks if row[2]]
        result['conflict_counts'] = [row[3] for row in checks if row[3]]
    return result


def run(args):
    # Match benchmark_vio.py's entry point, independent of installed node versions.
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from tools import benchmark_vio as bv
    cv2.setNumThreads(1)
    bv.rclpy.init(args=['--ros-args', '--log-level', 'error',
                         '-p', f'slam_yaml:={args.slam.resolve(strict=True)}',
                         '-p', f'extrinsic_yaml:={args.mount.resolve(strict=True)}',
                         '-p', f'camera_time_offset_ms:={args.shift_ms}'])
    node = bv.OpenVIOSLAMNode()
    try:
        events = bv.load(node, args.bag, 250)
        if args.image_hz is not None:
            events = list(thin_images(events, args.image_hz))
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
        rows = []
        if args.audit:
            estimate = trace_changes(VisualVelocity, rows)
        measure(VisualVelocity, 'integrate')
        measure(node, '_observe_velocity')
        try:
            data = bv.replay(node, events, round(args.shift_ms*1e6))
        finally:
            VisualVelocity.integrate = original
            if args.audit:
                VisualVelocity._estimate = estimate
        if 'velocity_ns' not in data:
            raise ValueError('Enable visual_velocity with a non-placeholder mount')
        duration = (events[-1][0]-events[0][0])*1e-9
        print(json.dumps(dict(excluded_fraction=area, emitted=len(data['velocity_ns']),
                              observer_cpu_s=sum(elapsed.values())*1e-9,
                              observer_core_pct=sum(elapsed.values())*1e-7/duration)))
        if args.audit:
            print(json.dumps(activity_summary(events, data, round(args.shift_ms*1e6), rows)))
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
    parser.add_argument('--audit', action='store_true', help='Audit IMU activity and startup gates')
    parser.add_argument('--image-hz', type=float, help='Thin only camera events for rate comparison')
    parser.add_argument('--exclude', type=Path, help='Board cache from this same capture')
    run(parser.parse_args())
