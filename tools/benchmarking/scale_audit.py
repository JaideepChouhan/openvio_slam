"""Run benchmark_vio with an offline CSV audit of metric support and filter motion.

Pass --audit-csv PATH in addition to the usual replay arguments. One row per
MetricMotion.update, including inactive output. The timestamps are corrected
IMU times. Each row describes the interval ending at that frame. The first
frame of each segment starts at the creation of the output observer.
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
    return dict(flow_norm=nx, imu_norm=ny,
                cosine=(x @ y) / (nx * ny) if nx and ny else None)


def audit(stream, replay):
    """Attribute raw increments without feeding any values back to the filter."""
    sources = ('propagation', 'zupt', 'visual')
    fields = ['segment', 'ns', 'time_s', 'step', 'fit_size', 'fit_age_s', 'conflicts',
              'sample', 'scale', 'active', 'continuing', 'recovered', 'pending_m',
              'flow_norm', 'imu_norm', 'cosine']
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
