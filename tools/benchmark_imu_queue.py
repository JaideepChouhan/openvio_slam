"""Read the same live IMU stream in two separate processes. No robot commands.

CPU includes ROS receipt, deserialization and VIO's actual IMU callback.
The two probe timelines are drained without running the image worker or EKF.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def measure(depth, start, seconds):
    root = Path(__file__).resolve().parents[1]
    sys.path[:0] = [str(root), str(root / 'openvio_slam/ros')]
    import psutil
    import rclpy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu
    from vio_node import OpenVIOSLAMNode, ImuTimeline

    class Receiver:
        def __init__(self):
            self._timeline = ImuTimeline()
            self._camera_ready = True
            self._imu_dt_window = []
            self._last_imu_t = None
            self._n_imu = 0
            self.last = None
            self.max_gap = 0

        def receive(self, msg):
            prev = self._last_imu_t
            OpenVIOSLAMNode._imu_callback(self, msg)
            if prev is not None:
                self.max_gap = max(self.max_gap, self._last_imu_t - prev)
            if self._n_imu % 4 == 0:
                self._timeline.take(self._last_imu_t, timeout=0)
            self.last = msg

    rclpy.init(args=[])
    node = rclpy.create_node(f'queue_budget_{depth}')
    receiver = Receiver()
    node.create_subscription(Imu, '/imu', receiver.receive, depth)
    process = psutil.Process()

    def spin_until(deadline):
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)

    try:
        spin_until(start)
        if receiver._n_imu < 50 or time.monotonic() > start + .1:
            raise RuntimeError("Insufficient warm-up, check /imu or increase --warmup")
        count = receiver._n_imu
        receiver.max_gap = 0
        begin = time.monotonic()
        cpu = time.process_time()
        spin_until(begin + seconds)
        cpu = time.process_time() - cpu
        wall = time.monotonic() - begin
        messages = receiver._n_imu - count
        if not messages:
            raise RuntimeError("No IMU traffic during sampling")
        mem = process.memory_full_info()
        result = dict(depth=depth, samples=messages, hz=messages/wall,
                      cpu_pct=100*cpu/wall, cpu_us_per_msg=1e6*cpu/messages,
                      pss_kib=mem.pss/1024, serialized_bytes=len(serialize_message(receiver.last)),
                      max_gap_ms=receiver.max_gap/1e6)
        # Deliberately delay only this test receiver, outside the CPU window.
        receiver.max_gap = 0
        before = receiver._n_imu
        time.sleep(.2)
        spin_until(time.monotonic() + .5)
        if receiver._n_imu == before:
            raise RuntimeError('IMU stopped during pause')
        result['pause_max_gap_ms'] = receiver.max_gap/1e6
        print(json.dumps(result))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=30)
    parser.add_argument('--warmup', type=int, default=6)
    parser.add_argument('--rounds', type=int, default=2)
    parser.add_argument('--worker', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--start', type=float, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if min(args.seconds, args.warmup, args.rounds) < 1:
        parser.error('Use positive seconds, warmup and rounds')
    if args.worker:
        return measure(args.worker, args.start, args.seconds)
    for i in range(args.rounds):
        start = time.monotonic() + args.warmup
        order = (10, 100) if i % 2 == 0 else (100, 10)
        workers = [subprocess.Popen(
            [sys.executable, __file__, '--worker', str(depth), '--start', str(start),
             '--seconds', str(args.seconds)], env=dict(os.environ, OPENBLAS_NUM_THREADS='1'))
            for depth in order]
        if any([worker.wait() for worker in workers]):
            raise SystemExit('A probe failed. Discard this pair.')


if __name__ == '__main__':
    main()
