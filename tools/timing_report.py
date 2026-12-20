"""Measure timestamp and transport proxies from a ROS 2 MCAP recording."""
import argparse
from collections import defaultdict

import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, Imu
from nav_msgs.msg import Odometry


def read_times(path):
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=path, storage_id="mcap"), rb.ConverterOptions("", ""))
    types = {"/imu": Imu, "/image": Image, "/odom": Odometry}
    reader.set_filter(rb.StorageFilter(topics=list(types)))
    streams = defaultdict(list)
    while reader.has_next():
        topic, data, receive = reader.read_next()
        stamp = deserialize_message(data, types[topic]).header.stamp
        streams[topic].append((receive, stamp.sec * 10**9 + stamp.nanosec))
    return streams


def stats(label, values):
    if len(values):
        print(label, "ms [min, median, P95, max]",
              np.round(np.percentile(values * 1e-6, [0, 50, 95, 100]), 3))


def report(streams, camera_shift_ns=0):
    for topic, rows in streams.items():
        receive, stamp = np.asarray(rows).T
        dt = np.diff(stamp)
        print(topic, len(stamp), "non-increasing", np.sum(dt <= 0))
        stats("interval", dt)
        stats("receive - header", receive - stamp)
        if topic == "/imu":
            stats("absolute deviation from 10 ms", abs(dt - 10_000_000))
    if not streams["/imu"] or not streams["/image"]:
        raise ValueError("Both /imu and /image are needed")
    ir, it = np.asarray(streams["/imu"]).T
    cr, ct = np.asarray(streams["/image"]).T
    idx = np.searchsorted(ir, cr, side="right") - 1
    valid = idx >= 0
    stats("latest received IMU stamp - image stamp", it[idx[valid]] - ct[valid])
    print("images inside IMU header span", np.sum((ct >= it[0]) & (ct <= it[-1])))

    if streams.get("/odom"):
        odom = np.asarray(streams["/odom"])[:, 1]
        targets = ct + camera_shift_ns
        matched = np.isin(odom, targets)
        in_span = (odom >= targets.min()) & (odom <= targets.max())
        print("odom matching corrected image time", matched.sum(), "/", len(odom))
        print("outside image span", (~in_span).sum(),
              "unmatched inside span", (in_span & ~matched).sum())
        if np.all(np.diff(it) > 0):
            indices = np.searchsorted(it, odom)
            valid = indices[(indices > 0) & (indices < len(it))]
            print("odom with surrounding IMU stamps", len(valid))
            stats("surrounding IMU interval", it[valid] - it[valid - 1])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--camera-shift-ms", type=float, default=0.,
                        help="Correction used to publish odometry. Raw input stats stay unchanged.")
    args = parser.parse_args()
    report(read_times(args.bag), round(args.camera_shift_ms * 1e6))
