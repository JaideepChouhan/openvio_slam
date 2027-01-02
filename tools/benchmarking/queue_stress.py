"""Laptop replay of recorded ROS arrivals into a dedicated, hardware-free domain.

Run worker and source separately in an unused local ROS domain, from the root
of the checkout. The source preloads decoded images to exclude disk stalls.
Only use short local captures that fit into memory.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import numpy as np


def worker(args):
    from openvio_slam.utils.rig import load_profile
    from openvio_slam.ros import vio_node
    offset = load_profile(args.rig)[2]
    process = vio_node.OpenVIOSLAMNode._process_frame
    first = None
    pauses = iter(args.pause_at)
    next_pause = next(pauses, float('inf'))

    def measured(node, stamp, gray):
        nonlocal first, next_pause
        now = time.monotonic()
        if first is None:
            first = now
        if now-first >= next_pause:
            time.sleep(args.stall_ms/1000)
            next_pause = next(pauses, float('inf'))
        cpu = time.process_time_ns()
        process(node, stamp, gray)
        if node._initialized:
            print(json.dumps(dict(t=now-first, frame=node._frame_id,
                                  wall_ms=(time.monotonic()-now)*1000,
                                  cpu_ms=(time.process_time_ns()-cpu)/1e6,
                                  drops=node._img_queue.stats()[0],
                                  points=node._map_pts_count)), flush=True)

    vio_node.OpenVIOSLAMNode._process_frame = measured
    try:
        vio_node.main(['--ros-args', '-p', f'slam_yaml:={args.slam.resolve(strict=True)}',
                       '-p', f'extrinsic_yaml:={args.rig.resolve(strict=True)}',
                       '-p', f'camera_time_offset_ms:={float(offset)}'])
    finally:
        vio_node.OpenVIOSLAMNode._process_frame = process


def check_frames(stamps, states, mapped, transforms):
    """Verify the ROS frame chain at every pose, independent of arrival order."""
    from scipy.spatial.transform import Rotation
    if set(stamps) != mapped.keys() or set(stamps) != transforms.keys():
        raise ValueError('Different timestamps in /odom, /openvio/map_odom or map -> odom')
    pose = np.array([mapped[t] for t in stamps])
    tf = np.array([transforms[t] for t in stamps])
    align = Rotation.from_quat(tf[:, [4, 5, 6, 3]])
    local = Rotation.from_quat(states[:, [7, 8, 9, 6]])
    rotation = Rotation.from_quat(pose[:, [4, 5, 6, 3]])
    delta = align.apply(states[:, :3]) + tf[:, :3] - pose[:, :3]
    linear = float(np.linalg.norm(delta, axis=1).max())
    angular = float((rotation.inv() * align * local).magnitude().max())
    if not (linear < 1e-8 and angular < 1e-8):
        raise ValueError(f'Inconsistent TF composition ({linear} m, {angular} rad)')
    return pose, tf, dict(max_m=linear, max_rad=angular)


def source(args):
    import rclpy
    from scipy.spatial.transform import Rotation
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from openvio_slam.utils.rig import load_profile

    shift = round(load_profile(args.rig)[2]*1e6)
    kinds = {'/image': Image, '/imu': Imu, '/camera_info': CameraInfo}
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=args.bag, storage_id='mcap'), rb.ConverterOptions('', ''))
    reader.set_filter(rb.StorageFilter(topics=list(kinds)))
    events = []
    while reader.has_next():
        topic, raw, t = reader.read_next()
        events.append((t, topic, deserialize_message(raw, kinds[topic])))
    del reader
    if {name for _, name, _ in events} != set(kinds):
        raise ValueError('Missing image, IMU or camera calibration stream')
    rclpy.init(args=[])
    node = rclpy.create_node('queue_replay')
    poses, stamps, ages = [], [], []

    mapped, transforms = {}, {}

    def record(table, header, p, q):
        stamp = header.stamp
        key = stamp.sec*10**9 + stamp.nanosec - delta - shift
        if key in table:
            raise ValueError('Duplicate frame timestamp')
        table[key] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]

    def receive_map(msg):
        if (msg.header.frame_id, msg.child_frame_id) != ('map', 'base_link'):
            raise ValueError('Unexpected map pose frames')
        record(mapped, msg.header, msg.pose.pose.position, msg.pose.pose.orientation)

    def receive_tf(msg):
        for tr in msg.transforms:
            if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'):
                record(transforms, tr.header, tr.transform.translation, tr.transform.rotation)

    def receive(msg):
        if args.verify_frames and (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_link'):
            raise ValueError('Unexpected local pose frames')
        h = msg.header.stamp
        ns = h.sec*10**9+h.nanosec
        ages.append((time.time_ns()-ns)/1e6)
        stamps.append(ns-delta-shift)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v = msg.twist.twist.linear
        poses.append([p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z])

    try:
        pubs = {name: node.create_publisher(kind, name, 100 if name == '/imu' else 10)
                for name, kind in kinds.items()}
        if args.verify_frames:
            from tf2_msgs.msg import TFMessage
            node.create_subscription(Odometry, '/openvio/map_odom', receive_map, 100)
            node.create_subscription(TFMessage, '/tf', receive_tf, 100)
        node.create_subscription(Odometry, '/odom', receive, 100)
        deadline = time.monotonic()+10
        time.sleep(1.5)
        while any(p.get_subscription_count() == 0 for p in pubs.values()):
            if time.monotonic() >= deadline:
                raise RuntimeError('No matching worker on this domain')
            time.sleep(.1)
        if any(node.count_publishers(name) != 1 for name in kinds) or node.count_publishers('/odom') != 1:
            raise RuntimeError('Expected a dedicated domain and one worker')
        start = time.monotonic_ns()
        delta = time.time_ns()-events[0][0]
        for t, name, msg in events:
            target = start + t-events[0][0]
            while (remaining := target-time.monotonic_ns()) > 0:
                rclpy.spin_once(node, timeout_sec=min(remaining*1e-9, .025))
            h = msg.header.stamp
            h.sec, h.nanosec = divmod(h.sec*10**9+h.nanosec+delta, 10**9)
            pubs[name].publish(msg)
        end = time.monotonic()+1
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.04)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(poses) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError('Need an ordered odometry stream')
    states = np.asarray(poses, dtype=float)
    states[:, 3:6] = Rotation.from_quat(states[:, [7, 8, 9, 6]]).apply(states[:, 3:6])
    extra = {}
    if args.verify_frames:
        pose, tf, residual = check_frames(stamps, states, mapped, transforms)
        extra.update(map_pose=pose, map_from_odom=tf)
        print(json.dumps(dict(tf_residual=residual)))
    with args.output.open('xb') as f:
        np.savez(f, image_ns=stamps, states=states, age_ms=ages, **extra)
    print(json.dumps(dict(odom=len(stamps), age_ms_p50_p95_max=np.percentile(
        ages, [50, 95, 100]).tolist(), max_gap_ms=float(np.diff(stamps).max()/1e6))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rig', type=Path, default=Path('config/uno_phone_rig.yaml'))
    sub = parser.add_subparsers(dest='mode', required=True)
    run = sub.add_parser('worker')
    run.add_argument('--slam', type=Path, default=Path('config/indoor15.yaml'))
    run.add_argument('--stall-ms', type=int, default=300)
    run.add_argument('--pause-at', nargs='+', type=float, default=[])
    send = sub.add_parser('source')
    send.add_argument('--verify-frames', action='store_true',
                      help='Save and verify map pose and map -> odom at every local pose')
    send.add_argument('bag')
    send.add_argument('output', type=Path)
    args = parser.parse_args()
    if int(os.getenv('ROS_DOMAIN_ID', '0')) <= 0 or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        parser.error('Use a dedicated nonzero local ROS domain')
    sys.path.insert(0, str(Path.cwd()))
    if args.mode == 'worker':
        if args.stall_ms < 0 or args.pause_at != sorted(args.pause_at):
            parser.error('Use a nonnegative duration and ordered pause times')
        worker(args)
    else:
        if args.output.exists():
            parser.error('Output already exists')
        source(args)


if __name__ == '__main__':
    main()
