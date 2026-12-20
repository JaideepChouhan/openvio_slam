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
