"""Passive gap audit. Keep timestamps only, never save pixels or publish commands."""
import argparse
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, Image, Imu


def summary(rows):
    """Separate intervals in the source clock from local callback spacing."""
    stamps, wall, mono = np.asarray(rows, dtype=np.int64).T
    dt = np.diff(stamps)
    hz = (len(rows)-1) * 1e9 / (stamps[-1] - stamps[0]) if stamps[-1] > stamps[0] else 0.
    return dict(count=len(rows), hz=round(hz, 2), out_of_order=int((dt <= 0).sum()),
                max_stamp_ms=round(dt.max()/1e6, 2),
                max_receipt_ms=round(np.diff(mono).max()/1e6, 2),
                age_p95_ms=round(np.percentile(wall-stamps, 95)/1e6, 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=180.)
    args = parser.parse_args()
    if not np.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('Choose a finite positive duration')
    topics = {'/imu': Imu, '/camera/image_raw/compressed': CompressedImage,
              '/image': Image, '/odom': Odometry}
    rows = {key: [] for key in topics}

    def record(msg, topic):
        wall, mono = time.time_ns(), time.monotonic_ns()
        h = msg.header.stamp
        stamp = h.sec * 10**9 + h.nanosec
        history = rows[topic]
        if history:
            last_stamp, _, last_mono = history[-1]
            source, receipt = stamp-last_stamp, mono-last_mono
            threshold = 50_000_000 if topic == '/imu' else 500_000_000
            if source <= 0 or max(source, receipt) > threshold:
                print(f"{wall} {topic} header_ms={source/1e6:.2f} "
                      f"receipt_ms={receipt/1e6:.2f} age_ms={(wall-stamp)/1e6:.2f}", flush=True)
        history.append((stamp, wall, mono))

    rclpy.init()
    node = rclpy.create_node('trace_sensor_gaps')
    try:
        for topic, kind in topics.items():
            node.create_subscription(kind, topic, lambda msg, k=topic: record(msg, k), 100)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    for topic, history in rows.items():
        print(topic, summary(history) if len(history) > 1 else 'insufficient samples')
    if any(len(history) < 2 for history in rows.values()):
        raise SystemExit('One or more input topics missing')


if __name__ == '__main__':
    main()
