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
    ]
    monkeypatch.setattr(profile.psutil, 'process_iter', lambda fields: processes)
    groups = profile.discover()
    assert dict(groups) == {'phone_relay': processes[:1], 'rosbridge': processes[1:2],
                            'static_tf': processes[2:4]}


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
