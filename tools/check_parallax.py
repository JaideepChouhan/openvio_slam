"""Offline parallax check for lateral motion, independent of the velocity estimate."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

if __package__:
    from .calibrate_rig import gyro_path
    from .estimate_time_offset import bag_messages
    from .natural_replay import allowed, background_mask
else:
    from calibrate_rig import gyro_path
    from estimate_time_offset import bag_messages
    from natural_replay import allowed, background_mask


def residual(previous, current, k, rotation):
    """Rotate the new normalized ray back to the old axes, return pixel flow."""
    focal, center = k.diagonal()[:2], k[:2, 2]
    q = ((current-center)/focal) @ rotation[:, :2].T + rotation[:, 2]
    return q[:, :2]/q[:, 2, None]*focal+center-previous


def compare(old, new, rotation, k, mask):
    _, before, a = old
    _, after, b = new
    board = np.median(residual(a, b, k, rotation), axis=0)
    if abs(board[0]) < 4 or abs(board[1]) > abs(board[0]):
        return None
    pts = cv2.goodFeaturesToTrack(before, 250, .01, 8, mask=mask)
    if pts is None:
        return None
    q, ok, _ = cv2.calcOpticalFlowPyrLK(before, after, pts, None)
    back, good, _ = cv2.calcOpticalFlowPyrLK(after, before, q, None)
    valid = (ok & good).ravel().astype(bool) & allowed(mask, q[:, 0])
    valid &= np.linalg.norm((back-pts)[:, 0], axis=1) < 1.
    if valid.sum() < 10:
        return None
    flow = residual(pts[valid, 0], q[valid, 0], k, rotation)
    # At constant depth, the horizontal component should be nearly
    # constant under sideways translation. Forward motion is a confound.
    ratios = flow[:, 0]/board[0]
    return [abs(board[0]), int(valid.sum()), *np.percentile(ratios, [25, 50, 75])]


def main(args):
    from sensor_msgs.msg import Image, Imu
    cv2.setNumThreads(1)
    epoch = next(bag_messages(str(args.bag), {'/imu': Imu}))[1]
    ic = Rotation.from_matrix(yaml.safe_load(args.mount.read_text())['extrinsic']['R_IC'])
    with np.load(args.cache) as data:
        mask = background_mask(data)
        t, imu, k, d = (data[key] for key in ('t', 'imu', 'k', 'd'))
        path, _ = gyro_path(t, imu)
        rotation = Slerp(t, path)
        corners = {epoch+round(s*1e9): xy for s, xy in zip(data['v'], data['points'])}
        maps = cv2.initUndistortRectifyMap(k, d, None, k, tuple(data['size']), cv2.CV_32FC1)
    old, rows = None, []
    for _, ns, msg in bag_messages(str(args.bag), {'/image': Image}):
        s = (ns-epoch)*1e-9 + args.shift_ms*.001
        if ns not in corners or not t[0] <= s <= t[-1] or (old and s-old[0] < .25):
            continue
        gray = cv2.cvtColor(np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 3), cv2.COLOR_BGR2GRAY)
        pts = cv2.undistortPoints(corners[ns].reshape(-1, 1, 2), k, d, P=k)
        new = (s, cv2.remap(gray, *maps, cv2.INTER_LINEAR), pts[:, 0])
        if old and s-old[0] <= .35:
            a, b = rotation([old[0], s])*ic
            row = compare(old, new, (a.inv()*b).as_matrix(), k, mask)
            if row is not None:
                rows.append(row)
        old = new
    print(json.dumps(dict(pairs=len(rows), medians=np.median(rows, axis=0).tolist()
                          if rows else None)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('cache', type=Path)
    parser.add_argument('mount', type=Path)
    parser.add_argument('--shift-ms', type=float, required=True)
    main(parser.parse_args())
