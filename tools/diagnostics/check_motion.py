"""Compare two estimator revisions on deterministic motion with known poses."""
import argparse
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

# Run the same script in the reference checkout and in the current checkout.
sys.path.insert(0, str(Path.cwd()))
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.frontend.undistortion import PinholeCameraModel
from openvio_slam.utils.so3 import exp_map


def simulate(seed=103):
    rng = np.random.default_rng(seed)
    camera = PinholeCameraModel(dict(fx=517., fy=518., cx=320., cy=240.))
    filt = MSCKF(dict(window_size=12, pixel_noise=.5), camera,
                 dict(R_IC=np.eye(3), p_IC=np.zeros(3)))
    s = filt.state
    s.v_GI[0] = .55
    position = np.zeros(3)
    velocity = s.v_GI.copy()
    rotation = np.eye(3)
    states, truth, decisions = [], [], []
    dt = .01
    for frame in range(120):
        # Constant acceleration and angular rate over each IMU interval.
        for j in range(10):
            t = (frame * 10 + j) * dt
            acceleration = np.array([.09*np.cos(t), .12*np.sin(2*t), 0.])
            omega = np.array([0., 0., .18*np.sin(t)])
            specific = rotation.T @ (acceleration - filt.gravity)
            filt.propagate(omega + rng.normal(0, .0003, 3),
                           specific + rng.normal(0, .005, 3), dt)
            position += velocity * dt + acceleration * (.5 * dt**2)
            velocity += acceleration * dt
            rotation = rotation @ exp_map(omega * dt)

        filt.augment_state(frame)
        if frame % 10 == 0:
            points = position + rng.uniform([-.6, -.5, 3.], [.6, .5, 5.], (16, 3))
            tracks = [SimpleNamespace(observations=[]) for _ in points]
        for track, point in zip(tracks, points):
            local = rotation.T @ (point - position)
            obs = local[:2] / local[2] + rng.normal(0, .25/517., 2)
            track.observations.append((frame, obs))
        if frame % 10 == 9:
            # Include a deliberately corrupted correspondence per batch.
            tracks[0].observations[4][1][0] += .09
            decisions.extend(filt._process_feature(x) is not None for x in tracks)
            filt.update_with_features(tracks)
        states.append(np.concatenate((s.p_GI, s.v_GI, s.q_GI, s.b_g, s.b_a)))
        truth.append(position.copy())
    return dict(states=np.array(states), truth=np.array(truth),
                decisions=np.array(decisions), covariance=s.P)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--trials", type=int, default=1,
                        help="Run consecutive seeds starting at 103, stacking the output traces")
    args = parser.parse_args()
    if args.trials < 1:
        parser.error("--trials must be positive")
    runs = [simulate(103 + i) for i in range(args.trials)]
    data = runs[0] if len(runs) == 1 else {
        key: np.stack([run[key] for run in runs]) for key in runs[0]}
    np.savez(args.output, **data)
    errors = np.linalg.norm(data["states"][..., :3] - data["truth"], axis=-1)
    accepted = int(data["decisions"].sum())
    print("position RMSE (m)", np.sqrt(np.mean(errors**2)),
          "peak (m)", errors.max(), "accepted", accepted, "/", data["decisions"].size)
    if len(runs) > 1:
        print("trial RMSE [min, median, max] (m)",
              np.percentile(np.sqrt(np.mean(errors**2, axis=1)), [0, 50, 100]))
    if any(not 0 < run["decisions"].sum() < run["decisions"].size for run in runs):
        raise RuntimeError("Expected both accepted and rejected features")
    if args.reference:
        with np.load(args.reference) as ref:
            np.testing.assert_array_equal(data["decisions"], ref["decisions"])
            for key in ("states", "covariance"):
                print(key, "maximum difference", np.max(abs(data[key] - ref[key])))
                np.testing.assert_allclose(data[key], ref[key], rtol=1e-9, atol=1e-9)


if __name__ == "__main__":
    main()
