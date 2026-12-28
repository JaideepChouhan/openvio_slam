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


def test_short_stall_retains_flow_pairs_then_resumes_mapping():
    now = [0.]
    q = FrameQueue(capacity=6, burst_budget_s=.18, period_s=1/15, clock=lambda: now[0])
    for i in range(5):
        now[0] = i/15
        q.put(i)
    for i in range(5):
        now[0] = .3 + .01*i
        assert q.get() == i
        assert q.busy()
    assert q.counts() == (0, 0, 3)
    now[0] = .4
    q.put(5)
    assert q.get() == 5 and not q.busy()


def test_stuck_worker_returns_to_normal_expiry_and_keeps_bound():
    now = [0.]
    q = FrameQueue(capacity=6, burst_budget_s=.18, period_s=1/15, clock=lambda: now[0])
    for i in range(5):
        now[0] = i/15
        q.put(i)
    now[0] = .27
    assert q.get() == 0
    now[0] = .35
    # A second slow service made the delay grow, so expire frames 1 and 2.
    assert q.get() == 3
    assert q.counts() == (0, 2, 1)
    for i in range(5, 13):
        q.put(i)
    assert q.counts()[0] == 3
    now[0] += .5
    assert q.get() == 12
    assert q.stats()[0] == 10


def test_queue_never_accumulates_unbounded_recovery_credit():
    now = [0.]
    q = FrameQueue(capacity=6, burst_budget_s=.18, period_s=1/15, clock=lambda: now[0])
    for i in range(6):
        now[0] = i / 15
        q.put(i)
    now[0] = .41
    assert q.get() == 2
    assert q.counts() == (0, 2, 1)
