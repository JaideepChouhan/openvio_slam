"""Run the real pyserial path on private pseudo-terminals. No robot needed."""
import os
import pty
import struct
from functools import reduce
from operator import xor

import pytest

rclpy = pytest.importorskip('rclpy')
from openvio_slam.imu.imu_publisher_node import IMUPublisherNode


def test_disconnect_and_reconnect_without_timer_growth(tmp_path):
    path = tmp_path / 'private_port'
    rclpy.init(args=['--ros-args', '-p', f'serial_port:={path}',
                     '-r', '__node:=imu_reconnect_test'])
    node = IMUPublisherNode()
    descriptors = set()

    def attach():
        master, slave = pty.openpty()
        descriptors.update((master, slave))
        path.symlink_to(os.ttyname(slave))
        node._next_open = 0.
        node._read_timer_cb()
        assert node._ser.is_open
        return master

    def write(master, tick):
        payload = struct.pack('<I9f', tick, *range(9))
        os.write(master, b'\xaa\x55' + payload + bytes([reduce(xor, payload)]))
        for _ in range(100):
            node._read_timer_cb()
            if node._last_arduino_ts == tick:
                return
        pytest.fail('Fresh sample missing')

    try:
        for _ in range(12):
            node._next_open = 0.
            node._read_timer_cb()
        assert len(list(node.timers)) == 2
        master = attach()
        write(master, 22000)
        node._rx_buf.extend(b'\xaa\x55')
        path.unlink()
        os.close(master)
        descriptors.remove(master)
        node._read_timer_cb()
        assert node._ser is None
        node._read_timer_cb()
        assert node._ser is None
        new_master = attach()
        assert not node._rx_buf and node._sample_clock.last_tick is None
        write(new_master, 3200)
        assert node._pkt_total == 2 and node._pkt_bad == 0
        assert len(list(node.timers)) == 2
    finally:
        if node._ser:
            node._ser.close()
        for fd in descriptors:
            os.close(fd)
        node.destroy_node()
        rclpy.try_shutdown()
