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


def test_burst_skips_all_expired_predecessors():
    now = [0.]
    q = FrameQueue(capacity=6, burst_budget_s=.18, clock=lambda: now[0])
    for i in range(4):
        q.put(i)
    now[0] = .19
    q.put(4)
    q.put(5)
    assert q.get() == 4 and q.get() == 5
    assert q.stats() == (4, (0., 0.))
