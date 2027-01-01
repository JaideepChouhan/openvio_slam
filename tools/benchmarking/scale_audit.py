"""Run benchmark_vio with an offline CSV audit of metric support and filter motion.

Pass --audit-csv PATH in addition to the usual replay arguments. One row per
MetricMotion.update, including inactive output. The timestamps are corrected
IMU times. Each row describes the interval ending at that frame. The first
frame of each segment starts at the creation of the output observer.
Flow, IMU and ramp vectors use the observer's fixed initial axes. Raw depth
is the pre-correction estimate. Blank ramp columns mean no correction.
Camera rotation (row major) maps camera to observer axes. The up vector
is the initial specific force expected at rest in those same axes.
"""
import argparse
import csv
from functools import wraps
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.msckf import MSCKF


def evidence(blocks):
    """Independently reconstruct the observer's three-block consistency test."""
    if len(blocks) != 3:
        return {}
    a, b, c = blocks

    def change(left, right):
        return left.dv - left.mean_dv + right.mean_dv + right.lever - left.lever

    ratio = (b.dt + c.dt) / (a.dt + b.dt)
    x = c.flow - b.flow - ratio * (b.flow - a.flow)
    y = change(b, c) - ratio * change(a, b)
    nx, ny = np.linalg.norm(x), np.linalg.norm(y)
    row = dict(flow_norm=nx, imu_norm=ny, k_s2=(b.dt+c.dt)*(a.dt+b.dt+c.dt)/6,
               cosine=(x @ y) / (nx * ny) if nx and ny else None)
    row.update({f'flow_{axis}_per_s': v for axis, v in zip('xyz', x)})
    row.update({f'imu_{axis}_mps': v for axis, v in zip('xyz', y)})
    return row


def audit(stream, replay):
    """Attribute raw increments without feeding any values back to the filter."""
    sources = ('propagation', 'zupt', 'visual')
    fields = ['segment', 'ns', 'time_s', 'step', 'fit_size', 'fit_age_s', 'conflicts',
              'sample', 'scale', 'active', 'continuing', 'recovered', 'pending_m',
              'flow_norm', 'imu_norm', 'cosine', 'k_s2', 'relative_depth',
              'raw_depth_m', 'depth_m']
    fields += [f'{name}_{axis}_{unit}' for name, unit in
               [('flow', 'per_s'), ('imu', 'mps'), ('ramp', 'mps3')] for axis in 'xyz']
    fields += [f'camera_R{i}' for i in range(9)] + [f'up_{axis}_mps2' for axis in 'xyz']
    fields += [f'{name}_{axis}_m' for name in (*sources, 'raw', 'output') for axis in 'xyz']
    writer = csv.DictWriter(stream, fieldnames=fields)
    writer.writeheader()
    totals = {name: np.zeros(3) for name in sources}
    segment = 0

    def track(method, name):
        @wraps(method)
        def run(filter_, *args, **kwargs):
            before = filter_.state.p_GI.copy()
            result = method(filter_, *args, **kwargs)
            totals[name] += filter_.state.p_GI - before
            return result
        return run

    init, update = MetricMotion.__init__, MetricMotion.update

    def start(motion, *args, **kwargs):
        nonlocal segment
        init(motion, *args, **kwargs)
        segment += 1
        motion._audit_start = None
        for vector in totals.values():
            vector.fill(0.)

    def frame(motion, ns, state, sample, gray=None):
        if motion._audit_start is None:
            motion._audit_start = ns
        before = motion.position.copy()
        raw = state.p_GI - motion.raw
        update(motion, ns, state, sample, gray)
        o = motion.observer
        row = dict(segment=segment, ns=ns, time_s=(ns - motion._audit_start) * 1e-9,
                   step=int(o.step is not None), fit_size=len(o.fit),
                   fit_age_s=(ns - o.fit[-1][0]) * 1e-9 if o.fit else None,
                   conflicts=o.conflicts, sample=int(sample is not None),
                   scale=motion.scale, active=int(motion.active),
                   continuing=int(motion.continuing),
                   recovered=int(motion.recovered),
                   pending_m=np.linalg.norm(motion._reference - motion.position))
        if o.start_ns == ns:
            row.update(evidence(o.blocks))
        row['relative_depth'] = o.relative_depth
        row.update({f'camera_R{i}': v for i, v in enumerate((o.R @ o.ic).flat)})
        row.update({f'up_{axis}_mps2': v for axis, v in zip('xyz', 9.81*motion.origin_R[2])})
        if sample is not None:
            row['depth_m'] = sample.depth_m
            row['raw_depth_m'] = sample.raw_depth_m if sample.raw_depth_m is not None else sample.depth_m
            if sample.ramp_mps3 is not None:
                row.update({f'ramp_{axis}_mps3': v for axis, v in zip('xyz', sample.ramp_mps3)})
        for name, delta in dict(totals, raw=raw, output=motion.position - before).items():
            row.update({f'{name}_{axis}_m': value for axis, value in zip('xyz', delta)})
        writer.writerow(row)
        for vector in totals.values():
            vector.fill(0.)

    with (patch.object(MetricMotion, '__init__', start),
          patch.object(MetricMotion, 'update', frame),
          patch.object(MSCKF, 'propagate', track(MSCKF.propagate, 'propagation')),
          patch.object(MSCKF, 'update_zero_velocity', track(MSCKF.update_zero_velocity, 'zupt')),
          patch.object(MSCKF, 'update_with_features', track(MSCKF.update_with_features, 'visual'))):
        replay()


def main():
    from tools import benchmark_vio
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--audit-csv', type=Path, required=True)
    args, remaining = parser.parse_known_args()
    with args.audit_csv.open('x', newline='') as stream, patch.object(
            sys, 'argv', [sys.argv[0], *remaining]):
        audit(stream, benchmark_vio.main)


if __name__ == '__main__':
    main()
