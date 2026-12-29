"""Compare short VIO rotations with tracked rays on common image intervals."""
import sys
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from scipy.spatial.transform import Rotation

from tools.estimate_time_offset import bag_messages, read_bag


def compare(pairs, epoch_ns, r_ic, traces):
    """Use the same externally fitted camera mount for all replay variants."""
    stamps = np.rint(pairs[:, :2] * 1e9).astype(np.int64) + epoch_ns
    common = np.ones(len(pairs), dtype=bool)
    results = {}
    for path in traces:
        with np.load(path) as trace:
            ts = trace["image_ns"]
            if not np.all(np.diff(ts) > 0):
                raise ValueError("Expected increasing raw image stamps")
            indices = np.searchsorted(ts, stamps)
            common &= np.all(np.isin(stamps, ts), axis=1) & (indices[:, 1] == indices[:, 0]+1)
            q = trace["states"][:, 6:10]  # Hamilton scalar first
            results[str(path)] = indices, Rotation.from_quat(q[:, [1, 2, 3, 0]])
    if not common.any():
        raise ValueError("No common tracked intervals")
    dt = (pairs[common, 1] - pairs[common, 0])[:, None]
    observed = Rotation.from_rotvec((pairs[common, 2:] @ np.asarray(r_ic).T) * dt)
    scores = {}
    for path, (indices, attitude) in results.items():
        i, j = indices[common].T
        delta = attitude[i].inv() * attitude[j]
        deg = np.rad2deg((observed.inv() * delta).magnitude())
        scores[path] = dict(pairs=len(deg), rms_deg=float(np.sqrt(np.mean(deg**2))),
                            median_deg=float(np.median(deg)), p95_deg=float(np.percentile(deg, 95)))
    return scores


def main():
    from sensor_msgs.msg import Imu

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("fit", type=Path)
    parser.add_argument("traces", type=Path, nargs="+")
    parser.add_argument("--portrait-v7", action="store_true")
    args = parser.parse_args()
    fit = json.loads(args.fit.read_text())
    if fit.get("warnings") or fit.get("R_IC") is None:
        parser.error("Supply a successful multi-axis fit")
    cv2.setNumThreads(1)
    _, epoch, _ = next(bag_messages(args.bag, {"/imu": Imu}))
    _, _, pairs = read_bag(args.bag, args.portrait_v7)
    print(json.dumps(compare(pairs, epoch, fit["R_IC"], args.traces), indent=2))


if __name__ == "__main__":
    main()
