"""Audit recorded and replayed delivery of the IMU sample at or after each image."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np


def brackets(imu, images, target):
    """Find the first physical IMU sample on or after each corrected target."""
    for rows in (imu, images):
        if len(rows) < 2 or np.any(np.diff(rows[:, 0]) <= 0):
            raise ValueError('Expected ordered sensor timestamps')
    if len(target) != len(images):
        raise ValueError('Expected one target per image')
    idx = np.searchsorted(imu[:, 0], target)
    if np.any(target < imu[0, 0]) or np.any(idx >= len(imu)):
        raise ValueError('Missing IMU coverage at a recording boundary')
    return idx


def recorded(imu, images, published, offset_ns):
    """Use logger arrival order, keeping images that previously produced poses."""
    if not len(published) or np.any(np.diff(published) <= 0):
        raise ValueError('Need an ordered reference pose trace')
    selected = images[np.isin(images[:, 0], published)]
    if not np.array_equal(selected[:, 0], published):
        raise ValueError('Reference image stamps do not match this recording')
    idx = brackets(imu, selected, published + offset_ns)
    wait = imu[idx, 1] - selected[:, 1]
    dt = np.diff(imu[:, 0])
    return dict(samples=len(imu), images=len(images), poses=len(selected),
                sensor_gap_ms=float(dt.max()/1e6), sensor_gaps=int((dt > 50_000_000).sum()),
                arrival_gap_ms=float(np.diff(imu[:, 1]).max()/1e6),
                later=int((wait > 0).sum()), latest_ms=float(wait.max()/1e6),
                over_50ms=int((wait > 50_000_000).sum()))


def read_bag(path):
    import rosbag2_py as rb
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, Imu

    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(path), storage_id='mcap'), rb.ConverterOptions('', ''))
    kinds = {'/imu': Imu, '/image': Image}
    reader.set_filter(rb.StorageFilter(topics=list(kinds)))
    rows = {topic: [] for topic in kinds}
    while reader.has_next():
        topic, raw, arrival = reader.read_next()
        stamp = deserialize_message(raw, kinds[topic]).header.stamp
        rows[topic].append((stamp.sec*10**9 + stamp.nanosec, arrival))
    return np.asarray(rows['/imu']), np.asarray(rows['/image'])


def replay(sent, imu, take):
    """Join exact sensor stamps. All three processes must share one host clock."""
    tx = sent[sent[:, 0] == 1]
    if not len(imu) or not len(take) or not np.array_equal(tx[:, 1], imu[:, 0]):
        raise ValueError('IMU headers differ between source and worker')
    if np.any(np.diff(imu[:, 0]) <= 0) or np.any(imu[:, 1:3] <= 0):
        raise ValueError('Need ordered IMU samples with local DDS timestamps')
    dds = imu[:, 2] - imu[:, 1]
    dispatch = imu[:, 3] - imu[:, 2]
    deadlines = take[take[:, 6] == 1]
    misses = []
    for target, begin, end, *_ in deadlines:
        i = np.searchsorted(imu[:, 0], target)
        item = dict(elapsed_ms=float((begin-take[0, 1])/1e6), wait_ms=float((end-begin)/1e6))
        if i < len(imu):
            item.update(schedule_delay_ms=float((tx[i, 3]-tx[i, 2])/1e6),
                        publish_ms=float((tx[i, 4]-tx[i, 3])/1e6),
                        dds_ms=float(dds[i]/1e6), dispatch_ms=float(dispatch[i]/1e6),
                        callback_after_timeout_ms=float((imu[i, 4]-end)/1e6))
        misses.append(item)
    return dict(samples=len(imu), attempts=len(take), timeouts=len(misses),
                max_wait_ms=float((take[:, 2]-take[:, 1]).max()/1e6),
                max_dds_ms=float(dds.max()/1e6), max_dispatch_ms=float(dispatch.max()/1e6),
                misses=misses)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    rec = sub.add_parser('recorded')
    rec.add_argument('bag', type=Path)
    rec.add_argument('trace', type=Path, help='Local odometry trace with original image_ns')
    rec.add_argument('--rig', type=Path, default=Path('config/uno_phone_rig.yaml'))
    test = sub.add_parser('replay')
    test.add_argument('source', type=Path)
    test.add_argument('worker', type=Path)
    args = parser.parse_args()
    if args.mode == 'recorded':
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
        from openvio_slam.utils.rig import load_profile
        offset = round(load_profile(args.rig)[2]*1e6)
        with np.load(args.trace, allow_pickle=False) as trace:
            result = recorded(*read_bag(args.bag), trace['image_ns'], offset)
    else:
        with np.load(args.source, allow_pickle=False) as src, np.load(args.worker, allow_pickle=False) as rx:
            result = replay(src['sent'], rx['imu'], rx['take'])
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
