"""Estimate t_imu = t_camera + offset from repeated turns of a rigid rig."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def ray_rotation(before, after, k, d):
    """Camera rotation vector in radians, assuming a static scene and little parallax."""
    def rays(points):
        xy = cv2.undistortPoints(points.reshape(-1, 1, 2), k, d).reshape(-1, 2)
        xyz = np.column_stack((xy, np.ones(len(xy))))
        return xyz / np.linalg.norm(xyz, axis=1, keepdims=True)

    if len(before) < 20:
        return None
    a, b = rays(before), rays(after)
    mask = np.ones(len(a), bool)
    # Fit the inverse scene rotation, so that R maps new rays to old rays.
    for _ in range(5):
        u, _, vt = np.linalg.svd(a[mask].T @ b[mask])
        r = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
        error = np.linalg.norm(a - b @ r.T, axis=1)
        limit = max(.003, 2.5 * np.median(error))
        mask = error <= limit
        if mask.sum() < max(20, .55 * len(a)):
            return None
    if np.median(error) > .012:
        return None
    return cv2.Rodrigues(r)[0].ravel()


def image_rotation(before, after, k, d):
    p = cv2.goodFeaturesToTrack(before, 240, .01, 12)
    if p is None or len(p) < 20:
        return None
    params = dict(winSize=(21, 21), maxLevel=3)
    q, ok, _ = cv2.calcOpticalFlowPyrLK(before, after, p, None, **params)
    back, good, _ = cv2.calcOpticalFlowPyrLK(after, before, q, None, **params)
    valid = ((ok & good).ravel() != 0) & (np.linalg.norm((back-p)[:, 0], axis=1) < 1.)
    return ray_rotation(p[valid], q[valid], k, d)


def bag_messages(path, types):
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message

    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=path, storage_id="mcap"), rb.ConverterOptions("", ""))
    reader.set_filter(rb.StorageFilter(topics=list(types)))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        ts = msg.header.stamp
        yield topic, ts.sec * 10**9 + ts.nanosec, msg


def portrait_v7_k(k, width, height):
    """Model the old canvas draw at 480x640 rotated into a 640x480 crop.

    Assumes K describes the undistorted *aspect ratio* of the same optical
    frame at full resolution. Does not restore pixels outside the crop.
    """
    if (width, height) != (640, 480):
        raise ValueError("The v7 portrait model requires a 640x480 canvas")
    sx, sy = height / width, width / height
    warp = np.array([[sx, 0, (width-1)*(1-sx)/2],
                     [0, sy, (height-1)*(1-sy)/2], [0, 0, 1]])
    return warp @ np.reshape(k, (3, 3))


def read_bag(path, portrait_v7=False):
    from sensor_msgs.msg import CameraInfo, Image, Imu

    imu, calib = [], None
    for topic, ns, msg in bag_messages(path, {"/imu": Imu, "/camera_info": CameraInfo}):
        if topic == "/imu":
            w = msg.angular_velocity
            imu.append((ns, (w.x, w.y, w.z)))
        else:
            values = (msg.width, msg.height, msg.distortion_model, tuple(msg.k), tuple(msg.d))
            if calib is not None and values != calib:
                raise ValueError("Camera calibration changed within recording")
            calib = values
    if len(imu) < 100:
        raise ValueError("Need a longer /imu recording")
    base = imu[0][0]
    t = np.array([ns - base for ns, _ in imu]) * 1e-9
    gyro = np.array([v for _, v in imu])
    check_gyro(t, gyro)
    if calib is None or calib[2] != "plumb_bob" or min(calib[3][0], calib[3][4]) <= 0:
        raise ValueError("Need calibrated /camera_info with plumb_bob distortion")
    k, d = np.reshape(calib[3], (3, 3)), np.asarray(calib[4])
    if portrait_v7:
        k = portrait_v7_k(k, *calib[:2])
    pairs = []
    previous = None
    count = 0
    for _, ns, msg in bag_messages(path, {"/image": Image}):
        if (msg.width, msg.height) != calib[:2] or msg.encoding != "bgr8" or msg.step != 3*msg.width:
            raise ValueError("Expected packed BGR8 at the calibration resolution")
        pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        gray = cv2.cvtColor(pixels, cv2.COLOR_BGR2GRAY)
        stamp = (ns - base) * 1e-9
        if previous is not None:
            start, old = previous
            dt = stamp - start
            if dt <= 0:
                raise ValueError("Non-increasing image stamps")
            if .02 <= dt <= .16:
                rot = image_rotation(old, gray, k, d)
                if rot is not None:
                    pairs.append([start, stamp, *(rot / dt)])
        count += 1
        previous = stamp, gray
    print(f"{len(imu)} IMU samples, {count} images, {len(pairs)} tracked pairs")
    return t, gyro, np.asarray(pairs)


def check_gyro(t, gyro):
    if not np.isfinite(gyro).all() or not np.all(np.diff(t) > 0):
        raise ValueError("Invalid readings or non-increasing IMU stamps")
    active = np.linalg.norm(gyro - np.median(gyro, axis=0), axis=1) > .12
    if active.sum() < 100:
        raise ValueError("Insufficient gyro motion for calibration")


def integrated(t, w, query):
    """Exact integral of the piecewise-linear measured rate, relative to t[0]."""
    dt = np.diff(t)
    prefix = np.r_[0., np.cumsum(dt * (w[1:] + w[:-1]) * .5)]
    i = np.clip(np.searchsorted(t, query) - 1, 0, len(t) - 2)
    delta = query - t[i]
    return prefix[i] + delta * (w[i] + .5 * delta * np.diff(w)[i] / dt[i])


def huber(errors, threshold=.12):
    return np.where(errors <= threshold, errors**2, threshold * (2*errors - threshold))


def align(visual, rates):
    """Solve for camera-to-IMU rotation at each trial offset with robust weights."""
    weights = np.ones(rates.shape[:2])
    for _ in range(5):
        cross = (rates * weights[:, :, None]).transpose(0, 2, 1) @ visual
        u, singular, vt = np.linalg.svd(cross)
        u[:, :, 2] *= np.linalg.det(u @ vt)[:, None]
        r = u @ vt
        residual = np.linalg.norm(rates - visual @ r.transpose(0, 2, 1), axis=2)
        weights = np.minimum(1., .12 / np.maximum(residual, 1e-12))
    cost = huber(residual).mean(axis=1)
    best = int(np.argmin(cost))
    return best, r[best], singular[best], cost


def metrics(visual, rates, r, best, zero):
    predicted = visual @ r.T
    def score(ix):
        residual = np.linalg.norm(rates[ix] - predicted, axis=1)
        denom = np.linalg.norm(predicted) * np.linalg.norm(rates[ix])
        if denom < 1e-6:
            raise ValueError("Insufficient angular motion for comparison")
        return dict(cosine=float(np.sum(rates[ix] * predicted) / denom),
                    rmse_rad_s=float(np.sqrt(np.mean(residual**2))),
                    median_rad_s=float(np.median(residual)))
    return dict(pairs=len(visual), zero=score(zero), fitted=score(best))


def estimate(t, gyro, pairs, limit_ms=250, reference=None):
    """Rows of pairs are start and end seconds, followed by camera rates in rad/s."""
    check_gyro(t, gyro)
    if len(pairs) < 80 or not np.isfinite(pairs).all():
        raise ValueError("Too few reliable image pairs or invalid rates")
    if limit_ms < 40 or limit_ms > 1000:
        raise ValueError("Choose a search limit between 40 and 1000 ms")
    grid = np.arange(-limit_ms, limit_ms + 1)
    margin = limit_ms / 1000.
    # Compare every candidate on identical frames. No interpolation across IMU outages.
    left, right = pairs[:, 0] - margin, pairs[:, 1] + margin
    valid = (left >= t[0]) & (right <= t[-1]) & (pairs[:, 0] < pairs[:, 1])
    gaps = np.r_[0, np.cumsum(np.diff(t) > .05)]
    i = np.maximum(0, np.searchsorted(t, left, side="right") - 1)
    j = np.minimum(len(t)-1, np.searchsorted(t, right))
    valid &= gaps[i] == gaps[j]
    pairs = pairs[valid]
    moving = np.flatnonzero(np.linalg.norm(pairs[:, 2:], axis=1) > .12)
    if len(moving) < 40:
        raise ValueError("Insufficient tracked rotation with continuous IMU coverage")
    # Trim long idle tails and leave a guard interval between fit and validation.
    split = pairs[moving[len(moving)//2], 0]
    pairs = pairs[(pairs[:, 0] >= pairs[moving[0], 0] - .5) &
                  (pairs[:, 1] <= pairs[moving[-1], 1] + .5)]
    start, end = pairs[:, :2].T
    fit, test = end < split - margin, start > split + margin
    if min(fit.sum(), test.sum()) < 40:
        raise ValueError("Insufficient tracked rotation for separate validation")
    vision = pairs[:, 2:]
    def averages(trials):
        offsets = trials[:, None] / 1000.
        return np.stack([(integrated(t, w, end + offsets) - integrated(t, w, start + offsets))
                         / (end - start) for w in gyro.T], axis=2)

    if reference is not None:
        if reference.get("warnings") or reference.get("R_IC") is None:
            raise ValueError("Need a successful multi-axis reference")
        r = np.asarray(reference["R_IC"])
        if (r.shape != (3, 3) or not np.allclose(r.T @ r, np.eye(3), atol=1e-6)
                or np.linalg.det(r) < 0):
            raise ValueError("Reference must contain a proper camera-to-IMU rotation")
        offset = int(reference["offset_ms"])
        if abs(offset) > limit_ms:
            raise ValueError("Reference offset outside the search grid")
        return dict(reference_offset_ms=offset,
                    independent=metrics(vision, averages(np.array([0, offset])), r, 1, 0))

    avg = averages(grid)
    zero = limit_ms
    best, r, singular, cost = align(vision[fit], avg[:, fit])
    # Hold the mounting orientation fixed throughout validation.
    held = huber(np.linalg.norm(avg[:, test] - vision[test] @ r.T, axis=2)).mean(axis=1)
    other = int(np.argmin(held))
    training = metrics(vision[fit], avg[:, fit], r, best, zero)
    validation = metrics(vision[test], avg[:, test], r, best, zero)
    outside = abs(grid - grid[best]) >= 40
    separation = float(cost[outside].min() - cost[best])
    reasons = []
    if max(abs(grid[best]), abs(grid[other])) == limit_ms:
        reasons.append("peak at search boundary")
    if min(training["fitted"]["cosine"], validation["fitted"]["cosine"]) < .85 or separation < .0005:
        reasons.append("weak or ambiguous peak")
    if abs(best - other) > 15:
        reasons.append("fit and validation offsets differ by over 15 ms")
    if held[best] >= held[zero] or validation["fitted"]["rmse_rad_s"] >= validation["zero"]["rmse_rad_s"]:
        reasons.append("no held-out error reduction")
    # A single rotation axis leaves a degree of freedom unobservable.
    identifiable = singular[1] > .05 * singular[0]
    return dict(offset_ms=int(grid[best]), validation_peak_ms=int(grid[other]),
                fit=training, validation=validation,
                R_IC=r.tolist() if identifiable else None,
                singular_values=singular.tolist(), separation_40ms=separation, warnings=reasons)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--limit-ms", type=int, default=250)
    parser.add_argument("--output", type=Path, help="Write the measured results as JSON")
    parser.add_argument("--reference", type=Path, help="Test a previous fit without refitting")
    parser.add_argument("--portrait-v7", action="store_true",
                        help="Test the old rotated portrait draw geometry offline")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    try:
        reference = json.loads(args.reference.read_text()) if args.reference else None
        report = estimate(*read_bag(args.bag, args.portrait_v7), limit_ms=args.limit_ms, reference=reference)
    except ValueError as error:
        parser.error(str(error))
    summary = json.dumps(report, indent=2, allow_nan=False)
    print(summary)
    if args.output:
        args.output.write_text(summary + "\n")
    if report.get("warnings"):
        raise SystemExit("Inconclusive result. Do not apply this offset.")


if __name__ == "__main__":
    main()
