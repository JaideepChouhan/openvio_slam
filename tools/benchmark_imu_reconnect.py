"""Count real ROS retry callbacks with a deliberately absent serial device."""
import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path.cwd()))
import rclpy
from openvio_slam.imu.imu_publisher_node import IMUPublisherNode


class Probe(IMUPublisherNode):
    attempts = 0

    def _try_open_port(self):
        self.attempts += 1
        super()._try_open_port()


if __name__ == '__main__':
    with TemporaryDirectory() as tmp:
        rclpy.init(args=['--ros-args', '-p', f'serial_port:={tmp}/missing',
                         '-r', '__node:=imu_reconnect_probe'])
        node = Probe()
        try:
            start = time.monotonic()
            cpu = time.process_time()
            while time.monotonic() - start < 18.5:
                rclpy.spin_once(node, timeout_sec=.02)
            print(dict(seconds=time.monotonic() - start, cpu_s=time.process_time() - cpu,
                       attempts=node.attempts, timers=len(list(node.timers))))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
