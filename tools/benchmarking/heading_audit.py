"""Replay benchmark_vio arguments and attribute gyro-bias changes by source.

This is an offline instrument. It adds no work to a running VIO node.
Each new MSCKF instance starts a separate budget. World-Z increments
are local rotation-vector projections, not a composed yaw angle.
"""
from functools import wraps
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools import benchmark_vio
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.utils.quaternion import quat_to_rot
import cv2
import numpy as np


def observe(method, name, budgets):
    @wraps(method)
    def run(f, *args, **kwargs):
        s = f.state
        q, bias = s.q_GI.copy(), s.b_g.copy()
        result = method(f, *args, **kwargs)
        if name == 'visual' and not result:
            return result
        # Retain totals only. A reset constructs a fresh filter.
        if not hasattr(f, '_heading_budget'):
            f._heading_budget = {}
            budgets.append(f._heading_budget)
        entry = f._heading_budget.setdefault(name, np.zeros(5))
        entry[0] += 1
        entry[1:4] += s.b_g - bias
        entry[4] += cv2.Rodrigues(s.R_GI @ quat_to_rot(q).T)[0][2, 0]
        return result
    return run


def main():
    if os.environ.get('ROS_DOMAIN_ID') == '0':
        raise SystemExit('Use an unused replay domain')
    budgets = []
    visual = observe(MSCKF._visual_update, 'visual', budgets)
    stop = observe(MSCKF.update_zero_velocity, 'zero_velocity', budgets)
    renewal = observe(MSCKF.renew_gyro_bias, 'stationary_bias', budgets)
    with (patch.object(MSCKF, '_visual_update', visual),
          patch.object(MSCKF, 'update_zero_velocity', stop),
          patch.object(MSCKF, 'renew_gyro_bias', renewal)):
        benchmark_vio.main()
    print(json.dumps({'corrections': [
        {key: dict(count=int(row[0]), delta_bias_dps=np.degrees(row[1:4]).tolist(),
                   sum_world_z_deg=float(np.degrees(row[4])))
         for key, row in budget.items()} for budget in budgets
    ]}, allow_nan=False))


if __name__ == '__main__':
    main()
