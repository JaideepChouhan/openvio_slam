"""Audit heading drift on a known final stationary hold. No motion detection.

Use a bag with a confirmed still ending, the rig YAML and one or more
live_trace.py or benchmark_vio.py outputs from the same bag. Positive
angles follow the right-hand rule about the VIO world Z axis.
"""
import sys
import argparse
import json
from pathlib import Path

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from scipy.spatial.transform import Rotation
import yaml


def hold(stamps, gyro, trace, shift_ns, seconds=15.):
    """Estimate mean residual rate and measure rotation over the same interval."""
    t = trace['image_ns'] + shift_ns
    x = trace['states']
    if (not np.isfinite(seconds) or seconds <= 0 or t.ndim != 1 or stamps.ndim != 1
            or len(t) < 2 or len(stamps) < 2 or gyro.shape != (len(stamps), 3)
            or x.ndim != 2 or len(x) != len(t) or x.shape[1] < 10
            or np.any(np.diff(t) <= 0) or np.any(np.diff(stamps) <= 0)
            or not np.isfinite(gyro).all() or not np.isfinite(x).all()):
        raise ValueError('Need finite states and gyro with ordered stamps')
    first = np.searchsorted(t, t[-1]-round(seconds*1e9))
    span = (t[-1]-t[first])*1e-9
    if span <= 0 or span < .95*seconds or np.diff(t[first:]).max() > 500_000_000:
        raise ValueError('Insufficient pose coverage in hold')
    start, stop = np.searchsorted(stamps, [t[first], t[-1]])
    if (stop-start < 2 or start == len(stamps) or stamps[start]-t[first] > 50_000_000
            or t[-1]-stamps[stop-1] > 50_000_000 or np.diff(stamps[start:stop]).max() > 50_000_000):
        raise ValueError('Insufficient IMU coverage in hold')
    w = gyro[start:stop]

    def rotations(states):
        return Rotation.from_quat(states[[first, -1]][:, [7, 8, 9, 6]])

    def rate(r):
        return float(np.degrees((r[1]*r[0].inv()).as_rotvec()[2])/span)

    result = dict(duration_s=float(span), gyro_samples=len(w),
                  gyro_mean_dps=np.degrees(w.mean(0)).tolist(),
                  gyro_std_dps=np.degrees(w.std(0)).tolist(),
                  output_world_z_dps=rate(rotations(x)))
    # Live odometry carries no bias. Never interpret padding as an estimate.
    raw = trace['filter_states'] if 'filter_states' in trace else x
    if raw.shape[1] >= 13:
        if len(raw) != len(t) or not np.isfinite(raw).all():
            raise ValueError('Filter trajectory does not match pose timestamps')
        bg = raw[first:, 10:13].mean(0)
        r = rotations(raw)
        # First-order diagnostic for a fixed attitude. A large rotation
        # or sustained external motion invalidates this interpretation.
        residual = r[0].apply(w.mean(0)-bg)
        result.update(bias_mean_dps=np.degrees(bg).tolist(),
                      residual_world_z_dps=float(np.degrees(residual[2])),
                      filter_world_z_dps=rate(r))
    return result


def main():
    from sensor_msgs.msg import Imu
    from tools.estimate_time_offset import bag_messages

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('rig', type=Path)
    parser.add_argument('traces', nargs='+', type=Path)
    parser.add_argument('--seconds', type=float, default=15.)
    args = parser.parse_args()
    offset = round(yaml.safe_load(args.rig.read_text())['camera_time_offset_ms']*1e6)
    stamps, gyro = [], []
    for _, ns, msg in bag_messages(args.bag, {'/imu': Imu}):
        g = msg.angular_velocity
        stamps.append(ns)
        gyro.append((g.x, g.y, g.z))
    result = {}
    for path in args.traces:
        with np.load(path, allow_pickle=False) as trace:
            result[str(path)] = hold(np.asarray(stamps), np.asarray(gyro), trace, offset, args.seconds)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
