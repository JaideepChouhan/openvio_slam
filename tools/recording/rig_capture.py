"""Record calibration data with a short pre-trigger buffer. No control publisher."""
import argparse
from collections import deque
from pathlib import Path
import time

import rclpy
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--seconds", type=float, default=65)
    parser.add_argument("--wait", type=float, default=600)
    parser.add_argument("--rate", type=float, default=.12,
                        help="Trigger angular speed in rad/s, zero for a stationary recording")
    args = parser.parse_args()
    if args.directory.exists() or min(args.seconds, args.wait) <= 0 or args.rate < 0:
        parser.error("Use a fresh directory, positive durations and a nonnegative trigger")
    topics = {"/image": Image, "/camera_info": CameraInfo, "/imu": Imu,
              "/odom": Odometry, "/camera/image_raw/compressed": CompressedImage}
    rclpy.init()
    node = rclpy.create_node("rig_capture")
    writer = None
    buffer = deque()
    motion = deque()
    started = time.monotonic()
    last_cam = 0
    deadline = started + args.wait

    def receive(topic, data):
        nonlocal writer, deadline, last_cam
        now = time.monotonic()
        row = (topic, data, time.time_ns())
        if writer is not None:
            writer.write(*row)
            return
        buffer.append((now, row))
        while buffer and now-buffer[0][0] > 7:
            buffer.popleft()
        if topic == "/image":
            last_cam = now
        if topic != "/imu" or now-last_cam > .4 or now-started < 5:
            return
        g = deserialize_message(data, Imu).angular_velocity
        if g.x**2 + g.y**2 + g.z**2 >= args.rate**2:
            motion.append(now)
        while motion and now-motion[0] > .25:
            motion.popleft()
        if len(motion) < 8:
            return
        writer = rb.SequentialWriter()
        writer.open(rb.StorageOptions(uri=str(args.directory), storage_id="mcap"),
                    rb.ConverterOptions("", ""))
        for name, kind in topics.items():
            msg_type = f"{kind.__module__.split('.')[0]}/msg/{kind.__name__}"
            writer.create_topic(rb.TopicMetadata(id=0, name=name, type=msg_type,
                                                serialization_format="cdr"))
        print(time.strftime("%T"), "Recording", args.directory, flush=True)
        for _, item in buffer:
            writer.write(*item)
        buffer.clear()
        deadline = now + args.seconds

    for topic, kind in topics.items():
        node.create_subscription(kind, topic, lambda data, name=topic: receive(name, data),
                                 100, raw=True)
    print(time.strftime("%T"), "Waiting for motion and camera", flush=True)
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        if writer is not None:
            writer.close()
            print(time.strftime("%T"), "Saved", args.directory, flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if writer is None:
        raise SystemExit("Timed out waiting for motion and camera")


if __name__ == "__main__":
    main()
