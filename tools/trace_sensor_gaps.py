"""Passive gap audit. Keep timestamps only, never save pixels or publish commands."""
import argparse
import time
import sys
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import CompressedImage, Image, Imu


def summary(rows):
    """Separate intervals in the source clock from local callback spacing."""
    stamps, wall, mono, sent, received, sequence = np.asarray(rows, dtype=np.int64).T
    dt = np.diff(stamps)
    hz = (len(rows)-1) * 1e9 / (stamps[-1] - stamps[0]) if stamps[-1] > stamps[0] else 0.
    stats = dict(count=len(rows), hz=round(hz, 2), out_of_order=int((dt <= 0).sum()),
                max_stamp_ms=round(dt.max()/1e6, 2),
                max_receipt_ms=round(np.diff(mono).max()/1e6, 2),
                age_p95_ms=round(np.percentile(wall-stamps, 95)/1e6, 2))

    if np.all(sent > 0) and np.all(received > 0):
        # Valid for local DDS system-clock timestamps. Use monotonic time
        # above for inter-callback gaps even if the wall clock is stepped.
        for name, ns in [('header_to_write', sent-stamps), ('dds', received-sent),
                         ('dispatch', wall-received), ('age', wall-stamps)]:
            stats[name + '_p99_ms'] = round(np.percentile(ns, 99)/1e6, 2)
            stats[name + '_max_ms'] = round(ns.max()/1e6, 2)
    if np.all(sequence > 0):
        stats['sequence_breaks'] = int(np.count_nonzero(np.diff(sequence) != 1))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=180.)
    parser.add_argument('--timing-only', action='store_true',
                        help='Subscribe to IMU, odometry and diagnostics without image copies')
    args = parser.parse_args()
    if not np.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('Choose a finite positive duration')
    topics = {'/imu': Imu, '/camera/image_raw/compressed': CompressedImage,
              '/image': Image, '/odom': Odometry}
    if args.timing_only:
        topics = {'/imu': Imu, '/odom': Odometry, '/diagnostics': DiagnosticArray}
    rows = {key: [] for key in topics}

    def record(msg, info, topic):
        wall, mono = time.time_ns(), time.monotonic_ns()
        h = msg.header.stamp
        stamp = h.sec * 10**9 + h.nanosec
        history = rows[topic]
        if history and topic != '/diagnostics':  # slow heartbeat, summarize only
            last_stamp, _, last_mono = history[-1][:3]
            source, receipt = stamp-last_stamp, mono-last_mono
            threshold = 50_000_000 if topic == '/imu' else 500_000_000
            if source <= 0 or max(source, receipt) > threshold:
                print(f"{wall} {topic} header_ms={source/1e6:.2f} "
                      f"receipt_ms={receipt/1e6:.2f} age_ms={(wall-stamp)/1e6:.2f}", flush=True)
        history.append((stamp, wall, mono, info.get('source_timestamp') or 0,
                        info.get('received_timestamp') or 0,
                        info.get('publication_sequence_number') or 0))

    def callback(topic):
        return lambda msg, info: record(msg, info, topic)

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from openvio_slam.utils.local_transport import prepare_local_transport
    prepare_local_transport(camera=not args.timing_only)

    rclpy.init()
    node = rclpy.create_node('trace_sensor_gaps')
    try:
        for topic, kind in topics.items():
            node.create_subscription(kind, topic, callback(topic), 200 if args.timing_only else 100)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    for topic, history in rows.items():
        print(topic, summary(history) if len(history) > 1 else 'insufficient samples')
    if any(len(rows[k]) < 2 for k in topics if k != '/diagnostics'):
        raise SystemExit('One or more input topics missing')


if __name__ == '__main__':
    main()
