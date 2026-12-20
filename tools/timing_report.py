"""Measure timestamp and transport proxies from a ROS 2 MCAP recording."""
import argparse
from collections import defaultdict

import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, Imu


def read_times(path):
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=path, storage_id="mcap"), rb.ConverterOptions("", ""))
    reader.set_filter(rb.StorageFilter(topics=["/image", "/imu"]))
    streams = defaultdict(list)
    while reader.has_next():
        topic, data, receive = reader.read_next()
        stamp = deserialize_message(data, Imu if topic == "/imu" else Image).header.stamp
        streams[topic].append((receive, stamp.sec * 10**9 + stamp.nanosec))
    return streams


def stats(label, values):
    if len(values):
        print(label, "ms [min, median, P95, max]",
              np.round(np.percentile(values * 1e-6, [0, 50, 95, 100]), 3))


def report(streams):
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    report(read_times(parser.parse_args().bag))
