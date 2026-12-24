from openvio_slam.imu.sample_clock import SampleClock


def test_serial_batch_wrap_and_jitter():
    c = SampleClock(115200, 43)
    t = 10**15
    assert c.map_batch([2**32 - 10, 0, 10], t + c.wire_ns) == [
        t - 20_000_000, t - 10_000_000, t]
    assert c.map_batch([20], t + 18_000_000 + c.wire_ns) == [t + 10_000_000]
    assert c.map_batch([20, 19], t + 19_000_000) == [None, None]
    assert c.map_batch([30], t + 20_000_000 + c.wire_ns) == [t + 20_000_000]


def test_serial_reboot():
    c = SampleClock(115200, 43)
    c.map_batch([13000], 10**12)
    assert c.map_batch([4010], 10**12 + 5*10**9) == [10**12 + 5*10**9 - c.wire_ns]
    assert c.resets == 1


from openvio_slam.imu.timeline import ImuTimeline


def test_camera_splits_interval_without_double_counting():
    clock = ImuTimeline()
    for i in (10, 20, 30):
        clock.add(i * 10**6, float(i), -float(i))
    steps = []
    for ns in (15, 17, 30):
        reset, parts = clock.take(ns * 10**6)
        assert not reset and clock.cursor == ns * 10**6
        steps += parts
    assert [x[0] for x in steps] == [15., 17., 20., 30.]
    assert abs(sum(x[2] for x in steps) - .02) < 1e-12
    assert [x[3] for x in steps] == [0., 0., .01, .01]


def test_missing_bracket_order_and_gap():
    t = ImuTimeline()
    t.add(10, 1., 2.)
    assert t.take(5, 0) is None
    assert t.take(11, 0) is None
    assert not t.add(9, 1., 2.)
    assert t.take(10, 0) == (False, [])
    assert t.take(10, 0) is None
    t.add(100_000_000, 1., 2.)
    assert t.take(90_000_000, 0) is None
    assert t.take(100_000_000, 0) == (True, [])
    assert t.resets == 1


def test_overflow_and_stale_camera():
    t = ImuTimeline(capacity=3, max_lag_ns=25)
    for i in (10, 20, 30, 40):
        t.add(i, 0., 0.)
    assert t.take(10, 0) is None
    assert t.rejected['lag'] == 1
    reset, steps = t.take(35, 0)
    assert reset and len(steps) == 1


def test_delayed_rotation_integrates_only_to_image():
    # At 1 rad/s the arrival-time estimator would be 0.14 rad ahead.
    from openvio_slam.estimator.msckf import MSCKF
    from openvio_slam.frontend.undistortion import PinholeCameraModel
    from openvio_slam.utils.so3 import log_map
    import numpy as np

    f = MSCKF({}, PinholeCameraModel(dict(fx=510, fy=510, cx=320, cy=240)),
              dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
    t = ImuTimeline()
    start = 10**18
    for k in range(31):
        t.add(start + k * 10_000_000, np.array([0., 0., 1.]), np.array([0., 0., 9.81]))
    for i, offset in enumerate((75_000_000, 160_000_000)):
        _, steps = t.take(start + offset, timeout=0)
        for g, a, dt, _ in steps:
            f.propagate(g, a, dt)
        f.augment_state(i)
        np.testing.assert_allclose(log_map(f.state.camera_window[-1].R_GC),
                                   [0., 0., offset * 1e-9], atol=1e-12)
    assert t.lag_ns == 140_000_000


def test_camera_time_correction_preserves_source_and_crosses_seconds():
    from types import SimpleNamespace
    from openvio_slam.imu.timeline import camera_stamp

    raw = SimpleNamespace(sec=1797772900, nanosec=12_345_678)
    shifted = camera_stamp(raw, -47_000_000)
    assert (shifted.sec, shifted.nanosec) == (1797772899, 965_345_678)
    assert (raw.sec, raw.nanosec) == (1797772900, 12_345_678)
    assert camera_stamp(shifted, 47_000_000) == raw
    assert camera_stamp(raw, 0) == raw


def test_clock_step_is_distinct_from_usb_delay():
    c = SampleClock(115200, 43)
    start = c.map_batch([100], 10**12, 0)[0]
    # A queued packet 15 ms late still has a 10 ms sample interval.
    assert c.map_batch([110], 10**12+25_000_000, 25_000_000) == [start+10_000_000]
    assert c.clock_steps == 0
    # NTP advanced wall time by 420 ms while both packets were in flight.
    assert c.map_batch([120, 130], 10**12+450_000_000, 30_000_000) == [
        start+440_000_000, start+450_000_000]
    assert c.clock_steps == 1


def test_backward_clock_step_never_emits_a_duplicate():
    c = SampleClock(115200, 43)
    start = c.map_batch([0], 10**12, 0)[0]
    result = [c.map_batch([10*i], 10**12+(i-6)*10**7, i*10**7)[0]
              for i in range(1, 8)]
    assert result == [None]*6 + [start+10**7]
    assert c.clock_steps == 1


def test_reset_reports_loss_and_preserves_reason_through_rejected_frames():
    t = ImuTimeline(capacity=3)
    t.add(1, 0., 0.)
    t.take(1, 0)
    t.add(800_000_001, 0., 0.)
    assert t.take(700_000_001, 0) is None
    assert t.take(800_000_001, 0) == (True, [])
    assert t.last_reset == ('imu_gap', 800_000_000)
    for i in range(4):
        t.add(810_000_001 + 10_000_000*i, 0., 0.)
    assert t.take(840_000_001, 0) == (True, [])
    assert t.last_reset == ('imu_overflow', 30_000_000)
    assert t.reset_counts == {'imu_gap': 1, 'imu_overflow': 1}
