"""Sequential MCAP replay. Run from the checkout root with ROS 2 sourced."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

# Use the same direct entry point as CMake, including for older checkouts.
root = Path.cwd()
sys.path[:0] = [str(root), str(root / "openvio_slam/ros")]
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ.setdefault("ROS_DOMAIN_ID", "87")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import cv2
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from sensor_msgs.msg import Image, Imu, CameraInfo
from vio_node import OpenVIOSLAMNode


def load(node, path):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id="mcap"),
                bag.ConverterOptions("", ""))
    types = {"/image": Image, "/imu": Imu, "/camera_info": CameraInfo}
    reader.set_filter(bag.StorageFilter(topics=list(types)))
    events = []
    while reader.has_next():
        topic, data, t = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic == "/camera_info":
            node._camera_info_callback(msg)
        elif node._camera_ready:
            if topic == "/image":
                if msg.encoding != "bgr8" or msg.step != 3 * msg.width:
                    raise ValueError("Expected packed BGR8")
                pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                msg = (msg.header.stamp, pixels)
            events.append((t, topic, msg))
    return events


def replay(node, events, camera_shift_ns=0):
    times = {"/imu": [], "/image": []}
    states, stamps, decisions = [], [], []
    def instrument(filter_):
        original = filter_._process_feature

        def observe(feature, *args):
            result = original(feature, *args)
            decisions.append((feature.id, result is not None))
            return result

        filter_._process_feature = observe
        return filter_

    msckf = instrument(node._msckf)
    timeline = getattr(node, "_timeline", None)
    advance_ms, lags, residuals = [], [], []
    start = time.perf_counter()
    cpu = time.process_time()
    for t, topic, msg in events:
        tick = time.perf_counter()
        if topic == "/imu":
            node._imu_callback(msg)
        else:
            stamp, bgr = msg
            if timeline is not None:
                ns = stamp.sec * 10**9 + stamp.nanosec + camera_shift_ns
                stamp.sec, stamp.nanosec = divmod(ns, 10**9)
                if not node._advance_to(stamp, timeout=0):
                    continue
                advance_ms.append(1000 * (time.perf_counter() - tick))
                lags.append(timeline.lag_ns / 1e6)
                residuals.append(timeline.cursor - ns)
                if node._msckf is not msckf:
                    msckf = instrument(node._msckf)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            node._process_frame(stamp, node._camera_model.undistort_image(gray))
            if node._initialized:
                s = msckf.state
                stamps.append(t)
                states.append(np.concatenate((s.p_GI, s.v_GI, s.q_GI, s.b_g, s.b_a)))
        times[topic].append(1000 * (time.perf_counter() - tick))
    seconds = time.process_time() - cpu
    elapsed = time.perf_counter() - start
    if timeline is not None:
        print("sync", dict(images=len(lags), rejects=dict(timeline.rejected),
                           resets=timeline.resets, shift_ns=camera_shift_ns))
        if lags:
            print("pre-alignment lag [median,p95] ms", np.percentile(lags, [50, 95]),
                  "max cursor error ns", np.max(np.abs(residuals)),
                  "IMU advance per frame [mean,p95] ms", np.mean(advance_ms),
                  np.percentile(advance_ms, 95))
        if any(residuals):
            raise AssertionError("Filter advanced to the wrong frame time")
    if not states or not decisions:
        raise RuntimeError("No initialized trajectory or feature candidates")
    data = dict(stamps=np.array(stamps), states=np.array(states),
                decisions=np.array(decisions), covariance=msckf.state.P)
    for key in ("states", "covariance"):
        if not np.isfinite(data[key]).all():
            raise ValueError(f"Nonfinite {key}")
    print(json.dumps(dict(blas=os.environ["OPENBLAS_NUM_THREADS"], cv=cv2.getNumThreads(),
                          input_s=(events[-1][0]-events[0][0])*1e-9, wall_s=elapsed,
                          cpu_s=seconds, samples=len(states), candidates=len(decisions),
                          accepted=int(data["decisions"][:, 1].sum()),
                          peak_m=float(np.linalg.norm(data["states"][:, :3], axis=1).max()),
                          **{k: [len(v), np.mean(v), np.percentile(v, 95)]
                             for k, v in times.items()})))
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--camera-shift-ms", type=float, default=0.,
                        help="Offline only: add to legacy camera stamps before alignment")
    parser.add_argument("--cv", type=int, default=1)
    args = parser.parse_args()
    cv2.setNumThreads(args.cv)
    rclpy.init(args=["--ros-args", "--log-level", "error"])
    node = OpenVIOSLAMNode()
    try:
        data = replay(node, load(node, args.bag), round(args.camera_shift_ms * 1e6))
        np.savez(args.output, **data)
        if args.reference:
            with np.load(args.reference) as ref:
                for key in ("stamps", "decisions"):
                    np.testing.assert_array_equal(data[key], ref[key])
                for key in ("states", "covariance"):
                    print(key, "max absolute difference", np.max(abs(data[key] - ref[key])))
                    np.testing.assert_allclose(data[key], ref[key], atol=1e-9, rtol=1e-9)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
