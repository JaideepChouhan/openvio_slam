"""Serial parser tests. No physical port is opened."""
from functools import reduce
from operator import xor
import struct
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from openvio_slam.imu.imu_publisher_node import IMUPublisherNode
from openvio_slam.imu.sample_clock import SampleClock


def packet(kind, payload):
    return bytes([0xaa, kind]) + payload + bytes([reduce(xor, payload)])


def driver():
    node = Mock(_rx_buf=bytearray(), _pkt_total=0, _pkt_bad=0, _bad_events=0,
                _mpu_restarts=0, _mpu_retries=0, _sample_clock=SampleClock(115200, 43))
    node.get_clock().now().nanoseconds = 10**12
    node._parse_packet = lambda data: IMUPublisherNode._parse_packet(node, data)
    return node


def test_mixed_stream_all_chunk_boundaries(monkeypatch):
    # The ROS clock in driver() is frozen. Freeze the parser's monotonic
    # clock too so a scheduler pause cannot simulate a host clock jump.
    clock = Mock()
    clock.monotonic_ns.return_value = 10**9
    clock.monotonic.return_value = 1.
    monkeypatch.setattr('openvio_slam.imu.imu_publisher_node.time', clock)
    a = packet(0x55, struct.pack('<I9f', 100, *range(9)))
    b = packet(0x55, struct.pack('<I9f', 119, *range(9)))
    event = packet(0x56, struct.pack('<I6B', 110, 2, 0, 0x71, 1, 24, 16))
    stream = a + event + b + b'junk' * 15
    for split in range(len(stream) + 1):
        node = driver()
        for part in (stream[:split], stream[split:]):
            node._rx_buf.extend(part)
            IMUPublisherNode._process_buffer(node)
        assert node._mpu_retries == 1 and node._mpu_restarts == 0
        assert node._pkt_total == node._publish_imu_msg.call_count == 2
        assert node._sample_clock.last_tick == 119
        assert node._pkt_bad == node._bad_events == 0


def test_event_without_samples_and_bad_checksum():
    node = driver()
    event = packet(0x56, struct.pack('<I6B', 110, 2, 32, 0x71, 0x40, 0, 0))
    node._rx_buf.extend(event[:-1] + bytes([event[-1] ^ 1]) + event)
    IMUPublisherNode._process_buffer(node)
    assert node._bad_events == node._mpu_restarts == 1
    assert node._mpu_retries == node._pkt_total == node._pkt_bad == 0
    assert 'retry=32' in node._last_fault
    node._publish_imu_msg.assert_not_called()
