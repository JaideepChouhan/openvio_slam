"""Linux host cost of the running OpenVIO stack. No ROS subscriptions by default.

Run on the machine hosting the ROS processes. Optionally subscribe only to
small odometry messages, avoiding an extra raw image subscriber.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import time

import numpy as np
import psutil


COMPONENTS = {
    'openvio_slam_node': 'vio', 'live_depth.py': 'vio', 'web_controller_node': 'dashboard',
    'imu_publisher_node': 'imu', 'slam_bridge_node': 'camera_bridge',
    'phone_relay.py': 'phone_relay', 'rosbridge_websocket': 'rosbridge',
    'static_transform_publisher': 'static_tf',
}


def discover():
    groups = defaultdict(list)
    for process in psutil.process_iter(['cmdline']):
        argv = process.info['cmdline'] or []
        for arg in argv[:3]:
            label = COMPONENTS.get(Path(arg).name)
            if label:
                groups[label].append(process)
                break
    return groups


def cpu_time(group):
    total = 0.
    for p in group:
        if not p.is_running():
            raise RuntimeError(f'Process {p.pid} exited during measurement')
        value = p.cpu_times()
        total += value.user + value.system
    return total


def thread_times(groups):
    return {label: {(p.pid, t.id): t.user_time + t.system_time
                    for p in processes for t in p.threads()}
            for label, processes in groups.items()}


def busiest_threads(before, after, elapsed):
    """Use only threads present at both boundaries. Process totals include churn."""
    result = {}
    for label, current in after.items():
        previous = before[label]
        common = previous.keys() & current.keys()
        if not common:
            continue
        delta, pid, tid = max((current[k] - previous[k], *k) for k in common)
        result[label] = dict(pid=pid, tid=tid, cpu_pct=round(100 * delta / elapsed, 2))
    return result


def sample(groups, seconds, interval, node=None, threads=False):
    labels = sorted(groups)
    rows = []
    last = np.array([cpu_time(groups[k]) for k in labels])
    if threads:
        detail = []
        previous = thread_times(groups)
        psutil.cpu_percent(percpu=True)  # prime the host-wide counters
    start = prev = time.monotonic()
    for step in range(1, seconds // interval + 1):
        deadline = start + interval * step
        while (remaining := deadline - time.monotonic()) > 0:
            if node is None:
                time.sleep(remaining)
            else:
                import rclpy
                rclpy.spin_once(node, timeout_sec=min(remaining, .1))
        now = time.monotonic()
        current = np.array([cpu_time(groups[k]) for k in labels])
        rows.append(100 * (current - last) / (now - prev))
        if threads:
            snapshot = thread_times(groups)
            detail.append(dict(end_ns=time.time_ns(),
                               host_logical_cpu_pct=psutil.cpu_percent(percpu=True),
                               busiest_thread=busiest_threads(previous, snapshot, now - prev)))
            previous = snapshot
        prev, last = now, current
    cpu = np.array(rows)
    data = {}
    for i, key in enumerate(labels):
        mem = sum(p.memory_full_info().pss for p in groups[key])
        data[key] = dict(pids=[p.pid for p in groups[key]],
                         cpu_pct=round(float(cpu[:, i].mean()), 2),
                         pss_mib=round(mem / 2**20, 2))
    totals = cpu.sum(axis=1)
    result = dict(seconds=seconds, interval_s=interval, components=data,
                  missing=sorted(set(COMPONENTS.values()) - set(groups)),
                  cpu_pct=round(float(totals.mean()), 2),
                  cpu_p95_pct=round(float(np.percentile(totals, 95)), 2),
                  pss_mib=round(sum(g['pss_mib'] for g in data.values()), 2))
    if threads:
        result['thread_samples'] = detail
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--interval', type=int, default=2)
    parser.add_argument('--odom', action='store_true')
    parser.add_argument('--threads', action='store_true',
                        help='Log host CPU use and busiest thread per component each interval')
    args = parser.parse_args()
    if min(args.interval, args.seconds) <= 0 or args.seconds % args.interval:
        parser.error('Use positive seconds divisible by the sample interval')
    groups = discover()
    if not groups:
        parser.error('No local OpenVIO processes detected')
    node = None
    stamps = []
    if args.odom:
        import rclpy
        from nav_msgs.msg import Odometry
        rclpy.init(args=[])
        node = rclpy.create_node('pipeline_budget')
        def receive(msg):
            h = msg.header.stamp
            stamps.append((h.sec * 10**9 + h.nanosec, time.time_ns()))
        node.create_subscription(Odometry, '/odom', receive, 100)
    try:
        result = sample(groups, args.seconds, args.interval, node, threads=args.threads)
        if args.odom:
            if len(stamps) < 2 or stamps[-1][0] <= stamps[0][0]:
                raise RuntimeError('No usable odometry span')
            headers, received = np.array(stamps, dtype=np.int64).T
            result['odom'] = dict(samples=len(headers),
                hz=round(float((len(headers)-1)*1e9/(headers[-1]-headers[0])), 2),
                age_ms_p50_p95=np.percentile((received-headers)/1e6, [50, 95]).round(2).tolist(),
                max_stamp_gap_ms=round(float(np.diff(headers).max()/1e6), 2))
        print(json.dumps(result, indent=2))
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
