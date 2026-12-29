"""Run a separate VIO instance on live input. Stall only this test consumer.

Example with ROS sourced and stationary sensors already running:
    python3 tools/benchmarking/benchmark_gaps.py --pause-ms 200 --trials 3
"""
import argparse
import os
from pathlib import Path
import sys
import time

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(root), str(root / 'openvio_slam/ros')]
import numpy as np
import cv2
import rclpy
from vio_node import OpenVIOSLAMNode


class Probe(OpenVIOSLAMNode):
    suppress_until = 0.
    ignore_imu_until = 0.
    odometry = 0
    last_pose_time = 0.
    max_odom_gap = 0.
    last_position = None
    max_step = 0.

    def _imu_callback(self, msg):
        if time.monotonic() >= self.ignore_imu_until:
            super()._imu_callback(msg)

    def _image_callback(self, msg):
        if time.monotonic() >= self.suppress_until:
            super()._image_callback(msg)

    def _publish_odometry(self, stamp):
        # Exercise tracking and filtering without publishing test poses or TF.
        now = time.monotonic()
        if self.last_pose_time:
            self.max_odom_gap = max(self.max_odom_gap, now - self.last_pose_time)
        pos = self._msckf.state.p_GI.copy()
        if self.last_position is not None:
            self.max_step = max(self.max_step, np.linalg.norm(pos - self.last_position))
        self.last_position = pos
        self.last_pose_time = now
        self.odometry += 1

    def _timer_publish_map_points(self):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pause-ms', type=int, default=200)
    parser.add_argument('--settle-s', type=float, default=0.,
                        help='Additional warm-up after the first 15 odometry outputs')
    parser.add_argument('--trials', type=int, default=3)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--camera-only', action='store_true',
                      help='Suppress test images while continuing IMU callbacks')
    mode.add_argument('--imu-only', action='store_true',
                      help='Drop IMU callbacks in this process to test hard reset')
    args = parser.parse_args()
    if not 0 < args.pause_ms <= 5000 or args.trials < 1:
        parser.error('Use a pause of 1 to 5000 ms and at least one trial')
    if not np.isfinite(args.settle_s) or args.settle_s < 0:
        parser.error('Use a finite nonnegative settling interval')
    cv2.setNumThreads(1)
    rclpy.init(args=['--ros-args', '-r', '__node:=gap_benchmark',
                     '--log-level', 'warn'])
    node = Probe()

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    try:
        start = time.monotonic()
        while node.odometry < 15:
            if time.monotonic() - start > 20:
                raise RuntimeError("No stable VIO output. Check /imu, /camera_info and /image")
            spin(.1)
        spin(args.settle_s)
        base = node._timeline.resets
        pause = args.pause_ms / 1000.
        for i in range(args.trials):
            before = node._timeline.resets
            count = node.odometry
            node.max_odom_gap = node.max_step = 0.
            if args.imu_only:
                node.ignore_imu_until = time.monotonic() + pause
                spin(pause)
            elif args.camera_only:
                node.suppress_until = time.monotonic() + pause
                spin(pause)
            else:
                time.sleep(pause)
            spin(5.)
            if node.odometry == count:
                raise RuntimeError("No odometry after interruption")
            print(f"trial={i+1} resets={node._timeline.resets-before} "
                  f"max_step_mm={node.max_step*1000:.2f} odom={node.odometry-count} longest_pause_ms={node.max_odom_gap*1000:.1f}",
                  flush=True)
        print(f"total_resets={node._timeline.resets-base}")
    finally:
        # Let the worker finish native OpenCV calls before Python shutdown.
        node.suppress_until = float('inf')
        spin(.6)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
