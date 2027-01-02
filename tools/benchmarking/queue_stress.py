"""Laptop replay of recorded ROS arrivals into a dedicated, hardware-free domain.

Run worker and source separately in an unused local ROS domain, from the root
of the checkout. The source preloads decoded images to exclude disk stalls.
Only use short local captures that fit into memory. The IMU sender runs
independently with the driver's transport. Use --no-split-imu on the source
for the historical combined control. Pass --timing to each process with
distinct paths, then compare with imu_timing.py replay SOURCE WORKER.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import numpy as np


def trace_worker(node_type, timeline_type, path):
    """Instrument the actual subscriber and timeline, with no extra DDS reader."""
    events = {'imu': [], 'image': [], 'take': []}
    imu = node_type._imu_callback
    image = node_type._image_callback
    take = timeline_type.take

    def logged(callback, rows):
        def record(node, msg, info):
            start = time.time_ns()
            stamp = msg.header.stamp
            callback(node, msg)
            rows.append((stamp.sec*10**9 + stamp.nanosec, info.get('source_timestamp') or 0,
                         info.get('received_timestamp') or 0, start, time.time_ns()))
        return record

    def bracket(timeline, target, *args, **kwargs):
        start = time.time_ns()
        before = timeline.latest
        expired = timeline.rejected['no_right']
        result = take(timeline, target, *args, **kwargs)
        events['take'].append((target, start, time.time_ns(), before or 0,
                               timeline.latest or 0, int(result is not None),
                               timeline.rejected['no_right'] - expired))
        return result

    def finish():
        node_type._imu_callback = imu
        node_type._image_callback = image
        timeline_type.take = take
        with path.open('xb') as stream:
            np.savez(stream, **{k: np.asarray(rows, dtype=np.int64) for k, rows in events.items()})

    node_type._imu_callback = logged(imu, events['imu'])
    node_type._image_callback = logged(image, events['image'])
    timeline_type.take = bracket
    return finish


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

    finish = None
    if args.timing:
        finish = trace_worker(vio_node.OpenVIOSLAMNode, vio_node.ImuTimeline, args.timing)
    vio_node.OpenVIOSLAMNode._process_frame = measured
    try:
        vio_node.main(['--ros-args', '-p', f'slam_yaml:={args.slam.resolve(strict=True)}',
                       '-p', f'extrinsic_yaml:={args.rig.resolve(strict=True)}',
                       '-p', f'camera_time_offset_ms:={float(offset)}'])
    finally:
        vio_node.OpenVIOSLAMNode._process_frame = process
        if finish:
            finish()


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


def imu_source(link, events, timing):
    """Schedule IMU independently of image serialization, like the robot driver."""
    import rclpy
    from sensor_msgs.msg import Imu
    from openvio_slam.utils.local_transport import prepare_local_transport

    local = prepare_local_transport()
    rclpy.init(args=[])
    node = rclpy.create_node('queue_replay_imu')
    try:
        pub = node.create_publisher(Imu, '/imu', 10)
        deadline = time.monotonic() + 10
        while not pub.get_subscription_count():
            if time.monotonic() >= deadline:
                raise RuntimeError('No IMU reader on replay domain')
            time.sleep(.05)
        link.send(local)
        try:
            start, epoch, delta = link.recv()
        except EOFError:
            return  # Parent rejected the ROS graph before scheduling.
        sent = []
        for t, msg in events:
            pause = start + t - epoch - time.monotonic_ns()
            if pause > 0:
                time.sleep(pause * 1e-9)
            publish(pub, msg, t + delta, delta, True, sent if timing else None)
        link.send(sent)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        link.close()


def publish(pub, msg, scheduled, delta, imu, sent):
    h = msg.header.stamp
    h.sec, h.nanosec = divmod(h.sec*10**9+h.nanosec+delta, 10**9)
    if sent is None:
        pub.publish(msg)
        return
    begin = time.time_ns()
    pub.publish(msg)
    sent.append((int(imu), h.sec*10**9+h.nanosec, scheduled, begin, time.time_ns()))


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
    epoch, last = events[0][0], events[-1][0]
    sender = None
    poses, stamps, ages = [], [], []

    sent = []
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
        if args.split_imu:
            import multiprocessing
            ctx = multiprocessing.get_context('spawn')
            link, child = ctx.Pipe()
            samples = [(t, m) for t, name, m in events if name == '/imu']
            events = [row for row in events if row[1] != '/imu']
            sender = ctx.Process(target=imu_source, args=(child, samples, bool(args.timing)))
            sender.start()
            child.close()
        pubs = {name: node.create_publisher(kind, name, 100 if name == '/imu' else 10)
                for name, kind in kinds.items() if not (sender and name == '/imu')}
        if args.verify_frames:
            from tf2_msgs.msg import TFMessage
            node.create_subscription(Odometry, '/openvio/map_odom', receive_map, 100)
            node.create_subscription(TFMessage, '/tf', receive_tf, 100)
        node.create_subscription(Odometry, '/odom', receive, 100)
        if sender:
            if not link.poll(15):
                raise RuntimeError('IMU sender did not become ready')
            print(json.dumps(dict(imu_loopback=link.recv())), flush=True)
        deadline = time.monotonic()+10
        time.sleep(1.5)
        while True:
            counts = {name: node.count_publishers(name) for name in (*kinds, '/odom')}
            if any(n > 1 for n in counts.values()):
                raise RuntimeError(f'Expected one publisher per topic on a dedicated domain: {counts}')
            if all(counts.values()) and all(p.get_subscription_count() for p in pubs.values()):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Incomplete replay graph: {counts}')
            time.sleep(.1)
        lead = 100_000_000 if sender else 0
        start = time.monotonic_ns() + lead
        delta = time.time_ns() + lead - epoch
        if sender:
            link.send((start, epoch, delta))
        for t, name, msg in events:
            target = start + t-epoch
            while (remaining := target-time.monotonic_ns()) > 0:
                rclpy.spin_once(node, timeout_sec=min(remaining*1e-9, .025))
            publish(pubs[name], msg, t + delta, delta, name == '/imu', sent if args.timing else None)
        # A recording can continue collecting IMU after its final image.
        end = max(time.monotonic(), (start + last - epoch)*1e-9) + 1
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.04)
        if sender:
            if not link.poll(10):
                raise RuntimeError('IMU sender did not finish')
            sent.extend(link.recv())
            sender.join(5)
            if sender.exitcode != 0:
                raise RuntimeError('IMU sender failed')
    finally:
        if sender:
            link.close()
            if sender.is_alive():
                sender.terminate()
                sender.join(3)
        node.destroy_node()
        rclpy.shutdown()
    if len(poses) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError('Need an ordered odometry stream')
    states = np.asarray(poses, dtype=float)
    states[:, 3:6] = Rotation.from_quat(states[:, [7, 8, 9, 6]]).apply(states[:, 3:6])
    if args.timing:
        with args.timing.open('xb') as stream:
            np.savez(stream, sent=np.asarray(sent, dtype=np.int64))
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
    send.add_argument('--split-imu', action=argparse.BooleanOptionalAction, default=True,
                      help='Replay IMU in a separate process using the robot IMU transport')
    send.add_argument('bag')
    send.add_argument('output', type=Path)
    for command in (send, run):
        command.add_argument('--timing', type=Path, help='Write per-event timing to a fresh NPZ file')
    args = parser.parse_args()
    if args.timing and (args.timing.exists() or args.timing == getattr(args, 'output', None)):
        parser.error('Use a separate new timing path')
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
