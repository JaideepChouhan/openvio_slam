"""Audit stop decisions against nearby movement of a fixed calibration board."""
import sys
from pathlib import Path
import argparse
import json

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))



class StopTrace:
    """Replay only. Collect actual decisions without changing any filter input."""

    def __init__(self, node):
        self.pending = []
        self.rows = []
        integrate = node._integrate_sample

        def observe(gyro, accel, dt, physical_dt):
            integrate(gyro, accel, dt, physical_dt)
            if physical_dt and node._initialized:
                self.pending.append((round(physical_dt*1e9), np.linalg.norm(gyro),
                                     node._last_zupt_applied, node._zupt.state))

        node._integrate_sample = observe

    def finish_frame(self, timeline):
        if not self.pending:
            return
        # The timeline has already consumed the entire batch. Walk back
        # from its last physical sample, excluding split interpolations.
        ns = timeline.left[0]
        chunk = []
        for period, rate, used, state in reversed(self.pending):
            chunk.append((ns, rate, used, state))
            ns -= period
        self.rows.extend(reversed(chunk))
        self.pending.clear()

    def arrays(self):
        return dict(zupt_ns=np.array([r[0] for r in self.rows], dtype=np.int64),
                    zupt_rate=np.array([r[1] for r in self.rows]),
                    motion_state=np.array([r[3] for r in self.rows]),
                    zupt_applied=np.array([r[2] for r in self.rows], dtype=bool))


def audit(stamps, rate, applied, views, points):
    """Measure image motion around each IMU decision, independent of KLT."""
    if (len(stamps) == 0 or len(views) < 2 or len(views) != len(points)
            or not (stamps.shape == rate.shape == applied.shape)
            or np.any(np.diff(stamps) <= 0) or np.any(np.diff(views) <= 0)
            or not np.isfinite(rate).all() or not np.isfinite(points).all()):
        raise ValueError('Need ordered, finite board and IMU observations')
    i = np.searchsorted(views, stamps-100_000_000)
    j = np.searchsorted(views, stamps+100_000_000)
    valid = (j < len(views)) & (stamps-100_000_000 >= views[0])
    i, j = np.minimum(i, len(views)-1), np.minimum(j, len(views)-1)
    dt = (views[j]-views[i])*1.e-9
    valid &= (dt > .13) & (dt < .27)
    speed = np.median(np.linalg.norm(points[j]-points[i], axis=2), axis=1)/np.maximum(dt, .01)
    # Exclude intervals with a missing endpoint or a long gap at either edge.
    valid &= (abs(views[i]-stamps+100_000_000) <= 80_000_000)
    valid &= (abs(views[j]-stamps-100_000_000) <= 80_000_000)
    moving = valid & (speed > 35.)
    quiet = valid & (speed < 4.) & (rate < .03)
    if not valid.any():
        raise ValueError('No matching board intervals')
    return dict(steps=len(stamps), updates=int(applied.sum()), usable=int(valid.sum()),
                above_005_rad_s=int((applied & (rate > .05)).sum()),
                moving=int(moving.sum()), moving_updates=int((moving & applied).sum()),
                quiet=int(quiet.sum()), quiet_updates=int((quiet & applied).sum()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', help='Checkerboard extraction cache')
    parser.add_argument('traces', nargs='+', help='benchmark_vio.py --trace-zupt files')
    parser.add_argument('--camera-shift-ms', type=float, required=True)
    parser.add_argument('--bag', help='Original bag for caches without epoch_ns')
    args = parser.parse_args()
    with np.load(args.cache, allow_pickle=False) as data:
        if 'epoch_ns' in data:
            epoch = int(data['epoch_ns'])
        elif args.bag:
            from sensor_msgs.msg import Imu
            from tools.estimate_time_offset import bag_messages
            epoch = next(bag_messages(args.bag, {'/imu': Imu}))[1]
        else:
            parser.error('Provide --bag for this cache')
        times = epoch+np.rint(data['v']*1e9).astype(np.int64)+round(args.camera_shift_ms*1e6)
        pts = data['points']
    results = {}
    for path in args.traces:
        with np.load(path, allow_pickle=False) as z:
            results[path] = audit(z['zupt_ns'], z['zupt_rate'], z['zupt_applied'], times, pts)
            if 'motion_state' in z:
                stopped = z['motion_state'] == 'STATIONARY'
                results[path]['confirmed'] = audit(z['zupt_ns'], z['zupt_rate'], stopped, times, pts)
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
