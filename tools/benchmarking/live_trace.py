"""Audit recorded source rates and export live /odom for metric_drift.py."""
import sys
import argparse
import json
from pathlib import Path

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from scipy.spatial.transform import Rotation
import yaml

from tools.estimate_time_offset import bag_messages


def summarize(stamps, offset_ns):
    out = {}
    for topic, data in stamps.items():
        dt = np.diff(np.asarray(data, dtype=np.int64))
        if not len(dt) or np.any(dt <= 0):
            raise ValueError(f'Need ordered timestamps on {topic}')
        out[topic] = dict(samples=len(data), hz=float(1e9/dt.mean()),
                          gap_ms_p95_max=np.percentile(dt/1e6, [95, 100]).tolist())
    # The published pose already includes the IMU time correction.
    image_ns = np.asarray(stamps['/odom'], dtype=np.int64)-offset_ns
    camera = np.asarray(stamps['/camera_info'], dtype=np.int64)
    inside = camera[(camera >= image_ns[0]) & (camera <= image_ns[-1])]
    if not np.intersect1d(inside, image_ns).size:
        raise ValueError('No matching image times. Check the rig offset and recording')
    i = np.argmax(np.diff(image_ns))
    out['camera_in_odom_span'] = len(inside)
    out['camera_without_pose'] = int((~np.isin(inside, image_ns)).sum())
    out['camera_inside_largest_pose_gap'] = int(
        ((camera > image_ns[i]) & (camera < image_ns[i+1])).sum())
    return image_ns, out


def main():
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, CameraInfo
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('rig', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    shift = round(yaml.safe_load(args.rig.read_text())['camera_time_offset_ms']*1e6)
    kinds = {'/imu': Imu, '/camera_info': CameraInfo, '/odom': Odometry}
    stamps = {key: [] for key in kinds}
    rows = []
    for topic, ns, msg in bag_messages(args.bag, kinds):
        stamps[topic].append(ns)
        if topic == '/odom':
            pose = msg.pose.pose
            p, q, v = pose.position, pose.orientation, msg.twist.twist.linear
            rows.append([p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z])
    image_ns, result = summarize(stamps, shift)
    states = np.asarray(rows, dtype=float)
    # ROS twist is in the child frame. The replay state uses world velocity.
    states[:, 3:6] = Rotation.from_quat(states[:, [7, 8, 9, 6]]).apply(states[:, 3:6])
    with args.output.open('xb') as f:
        np.savez(f, image_ns=image_ns, states=states)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
