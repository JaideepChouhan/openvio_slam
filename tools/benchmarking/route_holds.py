"""Score externally marked A/B stops on a straight forward route at Indoor15."""
import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


def fallback_tail(image_ns, states, raw, active):
    """Isolate discarded corrections only if the recorded tail can be reconstructed."""
    from openvio_slam.estimator.metric_motion import MetricMotion
    from openvio_slam.estimator.visual_velocity import VisualVelocity

    indices = np.flatnonzero(active)
    if not len(indices) or indices[-1] == len(states)-1:
        raise ValueError('Need a metric segment followed by fallback')
    start = indices[-1]

    def run(cap):
        # The internal reference is absent from the trace. Test the hypothesis
        # that it had settled to the published position at the last active pose.
        output = states.copy()
        model = SimpleNamespace(position=states[start, :3].copy(),
                                _reference=states[start, :3].copy(),
                                CORRECTION_MPS=MetricMotion.CORRECTION_MPS,
                                MAX_PENDING_M=cap)
        shifts = []
        for i in range(start+1, len(states)):
            gap = image_ns[i]-image_ns[i-1]
            if not 0 < gap <= VisualVelocity.MAX_PAIR_NS:
                raise ValueError('Uncovered fallback interval')
            dt = gap*1e-9
            model._reference += raw[i, :3]-raw[i-1, :3]
            prior = model._reference.copy()
            MetricMotion._advance_output(model, raw[i, 3:6]*dt, dt)
            output[i, :3] = model.position
            if np.linalg.norm(model._reference-prior) > 1e-9:
                shifts.append(dict(seconds=(image_ns[i]-image_ns[0])*1e-9,
                                   world_cm=((model._reference-prior)*100).tolist()))
        return output, shifts

    baseline, shifts = run(MetricMotion.MAX_PENDING_M)
    if not np.allclose(baseline[:, :3], states[:, :3], rtol=0, atol=1e-9):
        raise ValueError('Recorded fallback positions differ from reconstruction')
    return run(np.inf)[0], shifts


def score(image_ns, states, marks, distance_cm, arm_m):
    """Use two seconds per confirmed stop, starting 0.5 s after its mark."""
    if (len(image_ns) != len(states) or not len(image_ns) or
            np.any(np.diff(image_ns) <= 0) or not np.isfinite(states).all()):
        raise ValueError('Expected ordered, finite poses')
    if not np.isfinite(distance_cm) or distance_cm <= 0:
        raise ValueError('Specify a positive measured separation')
    if len(marks) < 3 or len(marks) % 2 == 0:
        raise ValueError('Require A0 and one or more complete B/A pairs')
    r = Rotation.from_quat(states[:, [7, 8, 9, 6]])
    camera = states[:, :3] + r.apply(arm_m)
    stops = []
    for i, (name, ns) in enumerate(marks):
        if name != ('AB'[i % 2] + str((i+1)//2)):
            raise ValueError('Expected A0 B1 A1 B2 A2 ...')
        if i and ns - marks[i-1][1] < 2_500_000_000:
            raise ValueError('Overlapping holds')
        start = ns + 500_000_000
        end = start + 2_000_000_000
        a, b = np.searchsorted(image_ns, [start, end])
        # Require at least 10 Hz over the hold, including both boundaries.
        times = np.r_[start, image_ns[a:b], end]
        if b-a < 20 or np.diff(times).max() > 250_000_000:
            raise ValueError(f'Insufficient pose coverage at {name}')
        stops.append((name, int(b-a), np.median(camera[a:b], axis=0), r[a:b].mean()))

    _, _, origin, initial = stops[0]
    forward = initial.apply([1., 0., 0.])
    forward[2] = 0
    if np.linalg.norm(forward) < 0.5:
        raise ValueError('Expected upright rig with approximately horizontal body X')
    forward /= np.linalg.norm(forward)
    left = np.cross([0., 0., 1.], forward)
    rows = []
    previous = origin
    for name, count, position, orientation in stops[1:]:
        target = distance_cm if name.startswith('B') else 0.
        delta = (position-origin)*100
        rows.append(dict(mark=name, samples=count, forward_cm=delta @ forward,
                         left_cm=delta @ left, up_cm=delta[2],
                         leg_cm=100*np.linalg.norm(position-previous),
                         error_cm=np.linalg.norm(delta-target*forward),
                         rotation_deg=np.degrees((initial.inv()*orientation).magnitude())))
        previous = position
    return dict(stops=rows, stop_rmse_cm=np.sqrt(np.mean([x['error_cm']**2 for x in rows])),
                final_cm=rows[-1]['error_cm'],
                leg_mae_cm=np.mean([abs(x['leg_cm']-distance_cm) for x in rows]))


def main():
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('rig', type=Path)
    parser.add_argument('marks', type=Path, help='One label and Unix nanosecond timestamp per line')
    parser.add_argument('--distance-cm', type=float, required=True)
    parser.add_argument('--audit-fallback', action='store_true',
                        help='Use a matched replay to isolate the pending correction limit')
    args = parser.parse_args()
    arm = yaml.safe_load(args.rig.read_text())['extrinsic']['p_IC']
    marks = [(label, int(ns)) for label, ns in
             (line.split() for line in args.marks.read_text().splitlines() if line.strip())]
    with np.load(args.trace, allow_pickle=False) as data:
        result = score(data['image_ns'], data['states'], marks, args.distance_cm, arm)
        if args.audit_fallback:
            alternate, shifts = fallback_tail(data['image_ns'], data['states'],
                                              data['filter_states'], data['metric_active'])
            result['reference_shifts'] = shifts
            result['without_pending_limit'] = score(data['image_ns'], alternate, marks,
                                                    args.distance_cm, arm)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
