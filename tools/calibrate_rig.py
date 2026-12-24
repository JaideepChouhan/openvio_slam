"""Offline camera–IMU calibration with a fixed, measured planar checkerboard."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import interp1d
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp
import yaml

if __package__:
    from .estimate_time_offset import bag_messages, check_gyro
else:
    from estimate_time_offset import bag_messages, check_gyro


def board_points(columns, rows, square_mm):
    if min(columns, rows) < 3 or columns == rows or not 0 < square_mm < 1000:
        raise ValueError("Use a rectangular board and measured square width in mm")
    xy = np.mgrid[:columns, :rows].T.reshape(-1, 2)
    return np.column_stack(((xy - xy.mean(0)) * square_mm / 1000, np.zeros(len(xy))))


def corners(gray, pattern, direction):
    ok, pts = cv2.findChessboardCorners(
        gray, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK |
        cv2.CALIB_CB_ADAPTIVE_THRESH)
    if ok:
        cv2.cornerSubPix(gray, pts, (4, 4), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .01))
    else:
        ok, pts = cv2.findChessboardCornersSB(gray, pattern)
    if not ok:
        return None
    pts = pts.reshape(-1, 2)
    # Symmetric boards can return either 180-degree ordering. Capture with
    # roll within 60 degrees of the initial pose, including after dropouts.
    dx = pts[pattern[0]-1] - pts[0]
    if direction is not None and dx @ direction < 0:
        pts = pts[::-1].copy()
    return pts


def extract(path, columns, rows, square_mm):
    from sensor_msgs.msg import CameraInfo, Image, Imu

    obj = board_points(columns, rows, square_mm)
    info, direction = None, None
    imu, frames, points = [], [], []
    count = 0
    last = -1
    for topic, ns, m in bag_messages(str(path), {"/imu": Imu, "/image": Image,
                                                 "/camera_info": CameraInfo}):
        if topic == "/imu":
            w, a = m.angular_velocity, m.linear_acceleration
            imu.append((ns, w.x, w.y, w.z, a.x, a.y, a.z))
        elif topic == "/camera_info":
            values = (m.width, m.height, tuple(m.k), tuple(m.d), m.distortion_model)
            if info is not None and info != values:
                raise ValueError("Camera model changed during recording")
            info = values
        else:
            if ns <= last or m.encoding != 'bgr8' or m.step != 3*m.width:
                raise ValueError("Expected ordered packed BGR8 images")
            last = ns
            shape = (m.width, m.height)
            if count and shape != size:
                raise ValueError("Image size changed during recording")
            size = shape
            count += 1
            gray = cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(
                m.height, m.width, 3), cv2.COLOR_BGR2GRAY)
            pts = corners(gray, (columns, rows), direction)
            if pts is None:
                continue
            if direction is None:
                direction = pts[columns-1] - pts[0]
            frames.append(ns)
            points.append(pts)
    if not count or info is None or info[:2] != size or info[4] != 'plumb_bob':
        raise ValueError("Need matching /image and plumb_bob /camera_info")
    print(f"Checkerboard detected in {len(frames)} / {count} frames")
    if len(frames) < 40 or len(imu) < 300:
        raise ValueError("Insufficient target views or IMU samples")
    epoch = imu[0][0]
    return dict(t=np.array([r[0]-epoch for r in imu])*1e-9,
                imu=np.array([r[1:] for r in imu]), v=(np.array(frames)-epoch)*1e-9,
                points=np.array(points), obj=obj, size=np.array(size), frames=count,
                k=np.reshape(info[2], (3, 3)), d=np.array(info[3]),
                square_mm=square_mm, source=path.name)


def intrinsics(data):
    # Sample across the run. Reserve the independent bag for validation.
    indices = np.linspace(0, len(data["v"])-1, min(80, len(data["v"])), dtype=int)
    obj = data["obj"].astype(np.float32)
    rms, k, d, _, _ = cv2.calibrateCamera(
        [obj]*len(indices), list(data["points"][indices].astype(np.float32)),
        tuple(data["size"]), None, None, flags=cv2.CALIB_FIX_K3)
    w, h = data["size"]
    if (not np.isfinite(rms) or not .3*w < k[0, 0] < 3*w or
            not .75 < k[0, 0]/k[1, 1] < 1.3 or
            abs(k[0, 2]/w-.5) > .2 or abs(k[1, 2]/h-.5) > .2):
        raise ValueError("Unreliable intrinsics. Vary board tilt, position and distance")
    return k, d.ravel()


def poses(data, k, d):
    obj = data["obj"]
    times, attitudes, translations, errors = [], [], [], []
    for ts, pts in zip(data["v"], data["points"]):
        ok, r, p = cv2.solvePnP(obj, pts.astype(float), k, d)
        if not ok:
            continue
        cam = Rotation.from_rotvec(r.ravel())
        if (cam.apply(obj)[:, 2] + p[2, 0]).min() <= 0:
            continue
        pred = cv2.projectPoints(obj, r, p, k, d)[0].reshape(-1, 2)
        error = np.sqrt(np.mean(np.sum((pts-pred)**2, axis=1)))
        if error > 2 or not np.isfinite(error):
            continue
        errors.append(error)
        times.append(ts)
        attitudes.append(cam.inv().as_quat())
        translations.append(p.ravel())
    if len(times) < 40:
        raise ValueError("Too few usable poses. Check intrinsics, blur and target size")
    return (np.asarray(times), Rotation.from_quat(attitudes),
            np.asarray(translations), np.asarray(errors))


def gyro_path(t, imu):
    check_gyro(t, imu[:, :3])
    if np.max(np.diff(t)) > .05 or not np.isfinite(imu).all():
        raise ValueError("IMU gap or invalid sample. Repeat the capture")
    rest = imu[t < t[0]+2]
    if np.max(np.linalg.norm(rest[:, :3], axis=1)) > .05 or np.max(rest[:, 3:].std(0)) > .25:
        raise ValueError("Need two stationary seconds at the beginning")
    bias = rest[:, :3].mean(0)
    steps = Rotation.from_rotvec((.5*(imu[:-1, :3]+imu[1:, :3])-bias)*np.diff(t)[:, None])
    path = [Rotation.identity()]
    for step in steps:
        path.append(path[-1]*step)
    return Rotation.concatenate(path), bias


def nearest(t, queries):
    j = np.clip(t.searchsorted(queries), 1, len(t)-1)
    return j - (abs(t[j-1]-queries) < abs(t[j]-queries))


def hand_eye(t, path, v, wc, fixed=None):
    # R_WC(i)^T R_WC(j) = R_IC^T R_WI(i)^T R_WI(j) R_IC.
    gyro = Slerp(t, path)
    i = np.arange(len(v))
    j = nearest(v, v+.28)
    moving = (v > t[0]+.2) & (v[j] < t[-1]-.2) & (abs(v[j]-v-.28) < .08)
    i, j = i[moving], j[moving]
    cam = (wc[i].inv()*wc[j]).as_rotvec()
    moving = np.linalg.norm(cam, axis=1) > .035
    i, j, cam = i[moving], j[moving], cam[moving]
    if len(i) < 40:
        raise ValueError("Too few rotating board views")

    def delta(offset):
        return (gyro(v[i]+offset).inv()*gyro(v[j]+offset)).as_rotvec()

    measured = delta(0.)
    singular = np.linalg.svd(measured, compute_uv=False)
    if singular[0] < .35 or singular[1] < .15*singular[0]:
        raise ValueError("Need rotations about more than one axis")
    if fixed is None:
        seed = Rotation.align_vectors(measured, cam)[0]

        def residual(x):
            return (Rotation.from_rotvec(x[:3]).apply(cam)-delta(x[3])).ravel()

        result = least_squares(residual, np.r_[seed.as_rotvec(), 0.],
                               bounds=([-np.inf]*3+[-.18], [np.inf]*3+[.18]),
                               loss='soft_l1', f_scale=.008)
        if not result.success or abs(result.x[3]) > .175:
            raise ValueError("Clock offset hit the search boundary or fit failed")
        ic, shift = Rotation.from_rotvec(result.x[:3]), result.x[3]
    else:
        ic, shift = fixed
    error = np.degrees((Rotation.from_rotvec(ic.apply(cam)).inv() *
                        Rotation.from_rotvec(delta(shift))).magnitude())
    return ic, shift, dict(pairs=len(i), axes=singular.tolist(),
                           rotation_median_deg=float(np.median(error)),
                           rotation_p95_deg=float(np.percentile(error, 95)))


def lever_system(t, path, accel, v, board_in_camera, ic, shift):
    """Eliminate initial position and velocity with nonuniform second differences.

    In the gyro's initial frame G, p_GC = p_GI + R_GI p_IC. The measured
    board center in C gives p_GC up to a constant, -R_GI R_IC t_CW.
    """
    q = v + shift
    valid = (q > t[0]) & (q < t[-1])
    q, board_in_camera = q[valid], board_in_camera[valid]
    r = Slerp(t, path)(q).as_matrix()
    pc = -np.einsum('nij,nj->ni', r, ic.apply(board_in_camera))
    gi = path.as_matrix()

    def double_integral(y):
        velocity = cumulative_trapezoid(y, t, axis=0, initial=0)
        position = cumulative_trapezoid(velocity, t, axis=0, initial=0)
        return interp1d(t, position, axis=0, kind="cubic")(q)

    measured = double_integral(np.einsum('nij,nj->ni', gi, accel))
    bias = double_integral(gi)
    j = np.arange(len(q))
    i, k = nearest(q, q-.35), nearest(q, q+.35)
    mask = (abs(q[j]-q[i]-.35) < .08) & (abs(q[k]-q[j]-.35) < .08)
    i, j, k = i[mask], j[mask], k[mask]

    def diff(f):
        shape = (-1,) + (1,)*(f.ndim-1)
        return ((f[k]-f[j])/(q[k]-q[j]).reshape(shape)
                - (f[j]-f[i])/(q[j]-q[i]).reshape(shape))

    dr = diff(r)
    # Restrict the fit to informative windows. Static intervals carry no
    # direct information about the lever arm and can dominate the score.
    active = np.linalg.norm(dr, axis=(1, 2)) > .1
    if active.sum() < 40:
        raise ValueError("Insufficient angular acceleration for translation")
    gravity = .5*(q[k]-q[i])[:, None, None]*np.eye(3)
    design = np.concatenate([dr, -diff(bias), gravity], axis=2)
    return design[active].reshape(-1, 9), diff(pc-measured)[active].ravel()


def solve_lever(design, y, fixed=None):
    a, nuisance = design[:, :3], design[:, 3:]
    projected = a - nuisance @ np.linalg.lstsq(nuisance, a, rcond=None)[0]
    singular = np.linalg.svd(projected, compute_uv=False)
    if singular[-1] < 0.1*singular[0] or singular[-1] < .5:
        raise ValueError("Translation is underconstrained after bias and gravity removal")
    if fixed is not None:
        y = y - a @ fixed
        design = nuisance
    x = np.linalg.lstsq(design, y, rcond=None)[0]
    result = least_squares(lambda u: design @ u-y, x, loss="soft_l1", f_scale=.015)
    if not result.success:
        raise ValueError("Translation fit did not converge")
    error = np.linalg.norm(result.fun.reshape(-1, 3), axis=1)
    return dict(p_IC=(fixed if fixed is not None else result.x[:3]).tolist(),
                accel_bias=result.x[-6:-3].tolist(),
                gravity_norm=float(np.linalg.norm(result.x[-3:])),
                windows=len(error), leverage=singular.tolist(),
                median_m_s=float(np.median(error)),
                rms_m_s=float(np.sqrt(np.mean(error**2))))


def calibrate(data, k, d, reference=None):
    v, wc, board, errors = poses(data, k, d)
    t, imu = data["t"], data["imu"]
    path, bias = gyro_path(t, imu)
    ic, shift, fit = hand_eye(t, path, v, wc)
    design, y = lever_system(t, path, imu[:, 3:], v, board, ic, shift)
    solution = solve_lever(design, y)
    result = dict(source=str(data["source"]), usable=len(v), frames=int(data["frames"]),
                  square_mm=float(data["square_mm"]), gyro_bias=bias.tolist(),
                  median_px=float(np.median(errors)), p95_px=float(np.percentile(errors, 95)),
                  R_IC=ic.as_matrix().tolist(), offset_ms=float(1000*shift),
                  rotation=fit, translation=solution)
    if reference is not None:
        ref = Rotation.from_matrix(reference["R_IC"])
        offset = reference["offset_ms"]*.001
        p = np.asarray(reference["translation"]["p_IC"])
        _, _, locked = hand_eye(t, path, v, wc, (ref, offset))
        system = lever_system(t, path, imu[:, 3:], v, board, ref, offset)
        scores = {key: solve_lever(*system, fixed=arm)
                  for key, arm in [('zero', np.zeros(3)), ('placeholder', np.array([.1, 0, .05])),
                                   ('trained', p)]}
        result['held_out'] = dict(rotation=locked, translation=scores,
                                  rotation_difference_deg=float(np.degrees((ref.inv()*ic).magnitude())),
                                  offset_difference_ms=abs(shift-offset)*1000,
                                  position_difference_m=float(np.linalg.norm(p-solution["p_IC"])))
    return result


def review(train, repeat):
    """Engineering screening limits, not confidence intervals or survey accuracy."""
    warnings = []
    for run in (train, repeat):
        t = run['translation']
        if run['p95_px'] > 1.5 or run['usable'] < .5*run['frames']:
            warnings.append(f"{run['source']} has weak target observations")
        if (abs(t['gravity_norm']-9.81) > .35 or np.linalg.norm(t['accel_bias']) > .8
                or np.linalg.norm(t['p_IC']) > .5):
            warnings.append(f"{run['source']} has implausible metric parameters")
    val = repeat['held_out']
    if val['rotation_difference_deg'] > 3 or val['rotation']['rotation_median_deg'] > 1.5:
        warnings.append("Rotation does not transfer")
    if val['offset_difference_ms'] > 12:
        warnings.append("Time correction does not transfer")
    if val['position_difference_m'] > .025:
        warnings.append("Translation differs by more than 25 mm")
    scores = val['translation']
    if scores['trained']['median_m_s'] >= min(scores[s]['median_m_s'] for s in ('zero', 'placeholder')):
        warnings.append("Held-out median did not improve over both controls")
    return warnings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    detect = commands.add_parser("extract")
    detect.add_argument("bag", type=Path)
    detect.add_argument("cache", type=Path)
    detect.add_argument("--corners", type=int, nargs=2, default=[8, 6])
    detect.add_argument("--square-mm", type=float, required=True)
    solve = commands.add_parser("fit")
    solve.add_argument("train", type=Path)
    solve.add_argument("repeat", type=Path)
    solve.add_argument("--refit-intrinsics", action="store_true")
    solve.add_argument("--report", type=Path, required=True)
    solve.add_argument("--candidate", type=Path, help="Save only after validation passes")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    if args.command == "extract":
        np.savez_compressed(args.cache, **extract(args.bag, *args.corners, args.square_mm))
        return
    train, repeat = [dict(np.load(f, allow_pickle=False)) for f in (args.train, args.repeat)]
    if train['source'] == repeat['source'] or np.array_equal(train['imu'], repeat['imu']):
        parser.error("Use two independent captures")
    for field in ('size', 'obj', 'k', 'd'):
        if not np.array_equal(train[field], repeat[field]):
            parser.error(f"Target or camera mismatch in {field}")
    k, d = intrinsics(train) if args.refit_intrinsics else (train['k'], train['d'])
    first = calibrate(train, k, d)
    second = calibrate(repeat, k, d, first)
    warnings = review(first, second)
    camera = dict(k=k.tolist(), d=d.tolist(), size=train['size'].tolist())
    report = dict(camera=camera, train=first, repeat=second, warnings=warnings)
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2))
    if args.candidate:
        if warnings:
            parser.error("Screening failed. No new candidate written")
        config = dict(extrinsic=dict(R_IC=first['R_IC'], p_IC=first['translation']['p_IC']),
                      camera_time_offset_ms=first['offset_ms'], camera=camera,
                      recordings=[first['source'], second['source']])
        profile = yaml.safe_dump(config)
        with args.candidate.open('x') as stream:
            stream.write(profile)


if __name__ == '__main__':
    main()
