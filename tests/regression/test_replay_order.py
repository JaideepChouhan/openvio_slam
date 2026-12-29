"""The live worker can take an IMU callback while waiting on an image."""
from types import SimpleNamespace

import numpy as np
import pytest

from tools.benchmark_vio import bracket_live_images


def event(topic, ns):
    sec, nanosec = divmod(ns, 10**9)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    msg = (stamp, None) if topic == '/image' else SimpleNamespace(header=SimpleNamespace(stamp=stamp))
    return ns, topic, msg


def test_wait_for_recorded_bracket_without_moving_startup_or_extrapolating():
    events = [event('/image', 5), event('/imu', 10), event('/image', 15),
              event('/image', 21), event('/image', 26), event('/imu', 20),
              event('/imu', 25), event('/image', 31)]
    output = list(bracket_live_images(events, -2, np.array([15, 26])))
    # The intervening unselected frame still has to reach the pacer in order.
    assert [e[0] for e in output] == [5, 10, 20, 15, 21, 25, 26]


def test_matching_uses_corrected_time_once_across_second_boundary():
    events = [event('/imu', 999_999_990), event('/image', 1_000_000_010),
              event('/imu', 1_000_000_020)]
    assert list(bracket_live_images(events, -20, [1_000_000_010])) == events


def test_missing_final_bracket_cannot_be_reconstructed():
    with pytest.raises(ValueError, match='right IMU bracket'):
        list(bracket_live_images([event('/imu', 10), event('/image', 15)], 0, [15]))
