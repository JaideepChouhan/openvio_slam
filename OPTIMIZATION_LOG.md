# VIO optimization log

Follow-up to the [initial computation audit](COMPUTATION_REPORT.md). The audit timed a short segment. Here we replay the **whole usable recording**, including startup, before drawing conclusions. The original code is [52a5f2b](https://github.com/JaideepChouhan/openvio_slam/tree/52a5f2b).

## Plan and acceptance criteria

1. Establish a repeatable reference using the old estimator and the same inputs.
2. Limit numerical worker pools without reducing sensor rates, feature count or the pose window.
3. Reduce inertial work by exploiting covariance structure and removing unused integration.
4. Reduce visual work and bound retained state. Benchmark each step and reject regressions.
5. Validate the installed ROS stack under live load and document unresolved accuracy risks.

Targets for this laptop are 100 Hz IMU and 15 Hz camera input, mean IMU work below 1 ms, IMU P95 below 3 ms, mean image work below 20 ms, fewer than 1% queue drops and less than one logical CPU on average for live VIO. Treat these as separate tests. Mean service time alone cannot guarantee low drop rates.

## Reproduction

Use ROS 2 Jazzy with the workspace sourced. Run from the updated repository root. Choose an unused ROS domain. Use a local MCAP directory with /camera_info, packed BGR8 /image and /imu. Camera images and trajectory traces remain local.

```bash
export ROS_DOMAIN_ID=87
bag=/absolute/path/to/bag
bench="$PWD/tools/benchmark_vio.py"
out=$(mktemp -d)
mkdir "$out/base"
git archive 52a5f2b openvio_slam config | tar -x -C "$out/base"
(cd "$out/base" && OPENBLAS_NUM_THREADS=8 python3 "$bench" "$bag" "$out/ref.npz" --cv 8)
OPENBLAS_NUM_THREADS=1 python3 "$bench" "$bag" "$out/new.npz" --cv 1 --reference "$out/ref.npz"
```

The harness loads messages in bag order before starting the clock. It skips events before the first camera calibration. For each image it runs grayscale conversion, rectification, frame processing and publication. IMU samples use the node callback directly. The node runs in isolation without executor scheduling, network, periodic map publishing or live callback contention. A full recording needs enough RAM for decoded images. The /imu and /image triples are count, mean ms and P95 ms. CPU seconds sum work across threads.

The comparison requires matching initialized frame timestamps and per-feature IDs and acceptance decisions. It compares position, velocity, quaternion and both biases at every initialized camera frame plus the final full covariance with absolute and relative tolerances of 1e-9. A mismatch fails the command. These are regression checks against the original algorithm. Absolute accuracy needs independent motion ground truth.
