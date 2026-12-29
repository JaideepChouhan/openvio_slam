"""Measure VIO stages during benchmark_vio replay, with the live stack isolated.

Pass the same arguments as tools/benchmark_vio.py. Run from the checkout root.
Times are calling-thread CPU per method invocation. The selected methods do
not nest. Camera transport, JPEG decoding and other ROS nodes are excluded.
"""
from collections import defaultdict
from functools import wraps
import json
import os
from pathlib import Path
import sys
import time

# benchmark_vio initializes the replay ROS domain and native worker limits.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools import benchmark_vio
from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.frontend.feature_manager import FeatureManager
from openvio_slam.frontend.undistortion import PinholeCameraModel
import numpy as np


def main():
    if os.environ.get("ROS_DOMAIN_ID") == "0":
        raise SystemExit("Use an unused replay domain")
    calls = defaultdict(list)
    points = {}
    node = benchmark_vio.OpenVIOSLAMNode

    def instrument(owner, method):
        original = getattr(owner, method)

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
        setattr(owner, method, timed)

    for owner, methods in [
        (node, ('_advance_to', '_track_features', '_observe_velocity',
                '_extract_new_features', '_triangulate_and_store', '_publish_odometry')),
        (PinholeCameraModel, ('undistort_image',)),
        (FeatureManager, ('process_frame',)),
        (MSCKF, ('update_with_features', 'augment_state')),
        (MetricMotion, ('update', 'cameras')),
    ]:
        for method in methods:
            instrument(owner, method)
    benchmark_vio.main()
    print(json.dumps(dict(points=points, stages={
        k: dict(n=len(v), thread_cpu_s=sum(v)/1e9, mean_ms=np.mean(v)/1e6,
                p95_ms=np.percentile(v, 95)/1e6)
        for k, v in calls.items()})))


if __name__ == '__main__':
    main()
