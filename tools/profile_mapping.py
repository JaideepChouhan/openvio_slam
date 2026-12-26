"""Measure VIO stages during benchmark_vio replay, with the live stack isolated.

Pass the same arguments as tools/benchmark_vio.py. Run from the checkout root.
"""
from collections import defaultdict
from functools import wraps
import json
import os
from pathlib import Path
import sys
import time

# benchmark_vio initializes the replay ROS domain and native worker limits.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools import benchmark_vio
import numpy as np


def main():
    if os.environ.get("ROS_DOMAIN_ID") == "0":
        raise SystemExit("Use an unused replay domain")
    calls = defaultdict(list)
    points = {}
    node = benchmark_vio.OpenVIOSLAMNode

    def instrument(method):
        original = getattr(node, method)

        @wraps(original)
        def timed(self, *args, **kwargs):
            before = time.thread_time_ns()
            result = original(self, *args, **kwargs)
            calls[method].append(time.thread_time_ns() - before)
            if method == '_triangulate_and_store':
                points['retained'] = self._map_pts_count
                points['capacity'] = self._MAX_MAP_PTS
                points['candidates'] = points.get('candidates', 0) + len(args[0])
                points['peak'] = max(points.get('peak', 0), self._map_pts_count)
            return result
        setattr(node, method, timed)

    for method in ('_advance_to', '_track_features', '_extract_new_features',
                   '_triangulate_and_store', '_publish_odometry'):
        instrument(method)
    benchmark_vio.main()
    print(json.dumps(dict(points=points, stages={
        k: dict(n=len(v), thread_cpu_s=sum(v)/1e9, p95_ms=np.percentile(v, 95)/1e6)
        for k, v in calls.items()})))


if __name__ == '__main__':
    main()
