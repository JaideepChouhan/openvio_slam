from types import SimpleNamespace

import pytest
pytest.importorskip('psutil')
from tools import profile_pipeline as profile


def test_discovery_excludes_browser_and_groups_transforms(monkeypatch):
    def proc(*args):
        return SimpleNamespace(info={'cmdline': list(args)})
    processes = [
        proc('/usr/bin/python3', '-u', 'tools/phone_relay.py', 'localhost'),
        proc('python3', '/opt/ros/jazzy/lib/rosbridge_server/rosbridge_websocket'),
        proc('/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher'),
        proc('/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher'),
        proc('chrome', 'https://localhost'),
        proc('python3', 'tools/benchmarking/profile_pipeline.py'),
        proc('python3', 'tools/benchmarking/live_depth.py', 'trace.npz'),
    ]
    monkeypatch.setattr(profile.psutil, 'process_iter', lambda fields: processes)
    groups = profile.discover()
    assert dict(groups) == {'phone_relay': processes[:1], 'rosbridge': processes[1:2],
                            'static_tf': processes[2:4], 'vio': processes[6:]}


def test_profile_uses_one_logical_cpu_as_100_percent_and_sums_pss(monkeypatch):
    now = [0.]
    def advance(dt):
        now[0] += dt
    def proc(pid, fraction):
        return SimpleNamespace(pid=pid, is_running=lambda: True,
                               cpu_times=lambda: SimpleNamespace(user=now[0]*fraction, system=0.),
                               memory_full_info=lambda: SimpleNamespace(pss=2**20))
    monkeypatch.setattr(profile, 'time', SimpleNamespace(monotonic=lambda: now[0], sleep=advance))
    result = profile.sample({'vio': [proc(1, .8)], 'static_tf': [proc(2, .3), proc(3, .1)]}, 6, 2)
    assert result['cpu_pct'] == result['cpu_p95_pct'] == 120.
    assert result['components']['static_tf']['cpu_pct'] == 40.
    assert result['pss_mib'] == 3.
    assert 'imu' in result['missing']
    assert 'thread_samples' not in result


def test_thread_samples_distinguish_host_load_and_component_threads(monkeypatch):
    now = [0.]
    def advance(dt):
        now[0] += dt
    def threads():
        return [SimpleNamespace(id=tid, user_time=now[0]*user, system_time=now[0]*system)
                for tid, user, system in [(31, .55, .15), (32, .4, 0.)]]
    proc = SimpleNamespace(pid=30, is_running=lambda: True, threads=threads,
                           cpu_times=lambda: SimpleNamespace(user=now[0]*.95, system=now[0]*.15),
                           memory_full_info=lambda: SimpleNamespace(pss=0))
    monkeypatch.setattr(profile, 'time', SimpleNamespace(monotonic=lambda: now[0], sleep=advance,
                                                        time_ns=lambda: int(now[0]*1e9)))
    samples = iter([[0., 0.], [100., 85.], [80., 65.]])
    monkeypatch.setattr(profile.psutil, 'cpu_percent', lambda percpu: next(samples))
    result = profile.sample({'vio': [proc]}, 4, 2, threads=True)
    assert result['cpu_pct'] == 110.
    assert result['thread_samples'] == [
        dict(end_ns=t, host_logical_cpu_pct=busy,
             busiest_thread={'vio': dict(pid=30, tid=31, cpu_pct=70.)})
        for t, busy in [(2_000_000_000, [100., 85.]), (4_000_000_000, [80., 65.])]]


def test_busiest_thread_ignores_exits_and_new_threads():
    before = {'vio': {(1, 2): 5., (1, 3): 1.}, 'other': {(4, 5): 1.}}
    after = {'vio': {(1, 3): 1.25, (1, 6): .8}, 'other': {(4, 7): .7}}
    assert profile.busiest_threads(before, after, 1.) == {
        'vio': dict(pid=1, tid=3, cpu_pct=25.)}
