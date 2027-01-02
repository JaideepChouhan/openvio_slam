"""Check transport diagnosis without a physical IMU or a running DDS graph."""
from types import SimpleNamespace

import numpy as np
import pytest

from tools.benchmarking.imu_timing import recorded, replay
from tools.benchmarking.queue_stress import publish, trace_worker


def test_recording_checks_physical_bracket_not_nearest_imu_or_camera_clock():
    # Uneven cadence and a negative camera offset. The first target is exact.
    imu = np.array([[10, 11], [20, 30], [30, 110], [40, 120]]) * 10**6
    camera = np.array([[16, 20], [27, 46], [42, 154]]) * 10**6
    report = recorded(imu, camera, camera[:2, 0], -6_000_000)
    assert report['latest_ms'] == 64
    assert report['later'] == report['over_50ms'] == 1
    assert report['arrival_gap_ms'] == 80 and report['sensor_gap_ms'] == 10
    assert report['samples'] == 4 and report['poses'] == 2
    with pytest.raises(ValueError, match='coverage'):
        recorded(imu, camera, camera[:, 0], 0)
    with pytest.raises(ValueError, match='match'):
        recorded(imu, camera, camera[:, 0]+1, -6_000_000)


def test_delayed_bracket_times_are_joined_by_exact_stamp():
    sent = np.array([[1, 100, 101, 103, 104], [0, 101, 120, 120, 121],
                     [1, 110, 112, 115, 116]])
    sent[:, 1:] *= 10**6
    imu = np.array([[100, 103, 105, 106, 107], [110, 115, 265, 267, 268]]) * 10**6
    take = np.array([[107, 120, 170, 100, 100, 0, 0]]) * 10**6
    assert replay(sent, imu, take)['timeouts'] == 0  # Other rejection
    take[0, -1] = 1
    report = replay(sent, imu, take)
    assert report['timeouts'] == 1
    late = report['misses'][0]
    assert late['dds_ms'] == 150 and late['dispatch_ms'] == 2
    assert late['callback_after_timeout_ms'] == 98
    assert late['schedule_delay_ms'] == 3 and late['publish_ms'] == 1
    with pytest.raises(ValueError, match='headers'):
        replay(sent, imu[:-1], take)


def test_instrumentation_preserves_callbacks_and_restores_worker(tmp_path):
    from openvio_slam.imu.timeline import ImuTimeline

    class Timeline(ImuTimeline):
        pass

    class Worker:
        def _imu_callback(self, msg):
            self.msg = msg

        def _image_callback(self, msg):
            self.img = msg

    stamp = SimpleNamespace(sec=12, nanosec=999_990_000)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
    worker = Worker()
    sent = []
    pub = SimpleNamespace(publish=lambda m: sent.append(m))
    publish(pub, msg, 0, 15_000, True, None)
    assert sent == [msg] and (stamp.sec, stamp.nanosec) == (13, 5000)
    original = Worker._imu_callback, Worker._image_callback, Timeline.take
    path = tmp_path/'worker.npz'
    finish = trace_worker(Worker, Timeline, path)
    try:
        worker._imu_callback(msg, dict(source_timestamp=42, received_timestamp=51))
        worker._image_callback(msg, {})
        assert worker.msg is msg and worker.img is msg
        timeline = Timeline()
        assert timeline.take(10, 0) is None
        timeline.add(10, np.zeros(3), np.zeros(3))
        assert timeline.take(10, 0) == (False, [])
    finally:
        finish()
    assert original == (Worker._imu_callback, Worker._image_callback, Timeline.take)
    with np.load(path) as data:
        assert data['imu'][0, :3].tolist() == [13_000_005_000, 42, 51]
        assert data['take'][:, -2:].tolist() == [[0, 1], [1, 0]]
