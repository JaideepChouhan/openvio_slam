from openvio_slam.frontend.frame_queue import FrameQueue


def test_burst_retains_order_and_records_wait():
    now = [0.]
    queue = FrameQueue(clock=lambda: now[0])
    queue.put("first")
    queue.put("second")
    now[0] = .005
    assert queue.get() == "first"
    assert queue.get() == "second"
    assert queue.stats() == (0, (.005, .005))


def test_overload_evicts_oldest_and_skips_stale_predecessor():
    now = [0.]
    queue = FrameQueue(clock=lambda: now[0])
    queue.put(1)
    queue.put(2)
    now[0] = .045
    queue.put(3)
    assert queue.stats()[0] == 1
    assert queue.get() == 3
    assert queue.stats() == (2, (0.,))
