# VIO optimization log

Follow-up to the [initial computation audit](baseline.md). The audit timed a short segment. Here we replay the **whole usable recording**, including startup, before drawing conclusions. The original code is [52a5f2b](https://github.com/JaideepChouhan/openvio_slam/tree/52a5f2b).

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

## 01 · Full reference run

The stationary MCAP captured 70 seconds including topic discovery. The usable span after CameraInfo was 67.373 seconds, with 6,712 IMU messages and 1,006 images. The original estimator produced 951 initialized frames. All 6,361 feature candidates were rejected. The initializer logged its existing linear-solve fallback. There is little parallax at rest, so this is a strong test of stationary propagation, zero-velocity correction and rejection cost, and a weak test of visual fusion. Peak displacement from the replay origin was 2.049 mm. Sequential replay uses more IMU samples than the overloaded live node did.

The live stack and browser controller remained active during the trials. CPU saturation and thermal behavior may differ between trials. The table uses seconds for wall and process CPU time, and milliseconds for service times. Each row is one pass unless marked otherwise.

| Change | Wall | CPU | IMU mean / P95 | Image mean / P95 | Comparison |
|---|---:|---:|---:|---:|---|
| Original 8 BLAS / 8 CV | 147.60 | 668.23 | 15.41 / 46.53 | 43.89 / 161.07 | Reference |
| 1 BLAS / 1 CV | 32.55 | 32.53 | 1.58 / 2.81 | 21.79 / 73.05 | Pass, maximum state difference 6.60e-16 |

## 02 · Native worker pools

The launch file now gives only the VIO process one OpenBLAS thread and one OpenCV thread. Set `vio_blas_threads:=8 vio_cv_threads:=8` to restore the old pool sizes for comparison. For direct execution, the node honors `OPENBLAS_NUM_THREADS` and `OPENVIO_CV_THREADS` and defaults both to one. The table's second run used the archived source with explicit thread counts to isolate this effect. No sensor data were downsampled. The remaining IMU and image means exceeded the targets.

## 03 · Reduce work per inertial measurement

For a 15-state inertial block and 12 fixed camera poses, the camera-camera block remains unchanged in propagation. Multiply the two cross blocks independently to retain any pre-existing roundoff asymmetry. For zero velocity, H selects columns 6–8. Compute the Joseph factors as `B = P - K P[6:9, :]`, then `B - B[:, 6:9] Kᵀ + σ² K Kᵀ`. The generic Joseph path remains for other measurements. Removed the node's preintegration calls because nothing read the deltas. The standalone preintegrator remains available.

The full pass took **29.55 s wall, 29.54 CPU-s**. IMU mean/P95 fell to **1.010/1.84 ms**. Image mean/P95 was 22.63/77.73 ms, slightly worse in this pass. Maximum differences were 9.58e-16 across frame states and 1.78e-15 in final covariance. All decisions matched. The mean IMU cost narrowly missed the target.

The tests compare the block method with dense propagation at three window sizes and repeatedly compare the velocity correction with dense Joseph under rotation and acceleration. A separate translating-camera test verifies that a feature with sufficient parallax is accepted and reduces an injected velocity error. All 41 software tests passed. The serial hardware script was excluded.

## 04 · Gate expensive operations early

Compute all pairwise bearing cosines as a small matrix product. Only the minimum cosine needs an inverse cosine. Keep the filter's all-pairs gate even when the camera returns to its starting pose. In the separate visualization pass the original first/last gate can run before the DLT solve. This changes which rejection reason gets counted first. The two paths retain separate poses and thresholds because the map uses corrected poses.

Reuse rotations within each batch and compute the projection derivative once per observation. Discard completed tracks from the active dictionary while returning them to both consumers. Retain only the 50 frame durations used by diagnostics.

Replay took **20.27 s wall and 20.27 CPU-s**. IMU mean/P95 was **0.996/1.82 ms** and image mean/P95 was **13.49/22.40 ms**. This saved 31% of the previous step's CPU time. The original decisions matched again. Maximum differences remained 9.58e-16 for states and 1.78e-15 for covariance. The near-zero parallax here favors early rejection. Moving scenes with accepted tracks require more work.

## 05 · Batch the clone corrections

The zero-velocity path still applied a separate exponential map, normalization and Hamilton product to every clone after each correction. Vectorizing these independent rotations reduces Python dispatch. The test compares the batch result with the original quaternion functions for zero, tiny and ordinary rotations. The filter also reuses its dynamics matrix and precomputes the process noise rate. This relies on the current scalar, isotropic noise per sensor and a rotation matrix with orthonormal columns. Revisit the shortcut if per-axis noise is introduced.

| Full recording | Wall s | CPU-s | IMU mean / P95 ms | Image mean / P95 ms |
|---|---:|---:|---:|---:|
| Original pools, original math | 147.60 | 668.23 | 15.41 / 46.53 | 43.89 / 161.07 |
| One worker per pool | 32.55 | 32.53 | 1.58 / 2.81 | 21.79 / 73.05 |
| Block propagation, velocity correction, remove unused deltas | 29.55 | 29.54 | 1.01 / 1.84 | 22.63 / 77.73 |
| Reuse camera geometry and gate early | 20.27 | 20.27 | 1.00 / 1.82 | 13.49 / 22.40 |
| Batch clone corrections and reuse inertial matrices | 17.35 | 17.34 | 0.66 / 1.22 | 12.83 / 21.81 |

The final row used 97.4% fewer process CPU-seconds than the first row and 46.7% fewer than the one-worker original math. All 951 frame timestamps and all 6,361 feature decisions matched. Maximum absolute differences were 8.75e-16 in the state trace and 1.67e-15 in the final covariance. Measured peak displacement remained 2.049 mm. The 44 software tests passed. These timings describe this machine and recording. The replay speedup includes contention and thermal effects from the active stack.

## 06 · Live check and a moving counterexample to the stationary test

Rebuilt the package with colcon and restarted only the estimator. The phone, serial publisher, relay, ROS bridge and browser controller stayed online. In a 65-second pidstat sample the estimator consumed **62.27%** of one logical CPU. The six monitored stack processes together used about 133%. The package sensor read 74°C at the end and the sampled thermal throttle counter did not increase.

Over a 60-second counter interval, 5,976 IMU callbacks gave 99.6 Hz. The node processed 884 frames and dropped 12 of 896 in its queue (**1.34%**). This missed the below-1% goal even though average service times were within budget. The old queue drained every pending pair to a single frame regardless of waiting time. Arrival bursts can cause losses even when the worker can catch up.

The reference replay accepted no feature constraints. To exercise moving visual updates, run this after the reproduction steps above.

```bash
motion="$PWD/tools/diagnostics/check_motion.py"
export OPENBLAS_NUM_THREADS=1
(cd "$out/base" && python3 "$motion" "$out/motion-ref.npz")
python3 "$motion" "$out/motion.npz" --reference "$out/motion-ref.npz"
```

This deterministic test starts with known initial velocity and generates 12 seconds of planar acceleration and yaw, 1,200 noisy IMU samples, 120 camera poses and 192 landmark tracks. One track per batch contains a corrupted observation. It bypasses initialization, image tracking and hardware timing. It compares unaligned positions with the simulated ground truth at each camera time.

Both revisions accepted the same 180 tracks and rejected the same 12. Position RMSE was **3.3685 cm** and peak error **7.8055 cm** for both. The largest state difference was 1.07e-12 and final covariance difference 2.20e-13. This supports equivalence of the filter under the simulated motion. It cannot establish moving accuracy on the robot.

## 07 · Camera bursts and live deployment

The [frame queue](../../../openvio_slam/frontend/frame_queue.py) retains at most two images. A short burst now preserves order. When two frames are pending and the older frame has already waited over 25 ms, the worker skips it. Overflow evicts the oldest, preserving the latest input. The 25 ms budget is a tuning choice for this 15 Hz stream. It does not cap the delay of a lone frame. The new queue P95 measures local callback-to-worker wait over the most recent 150 processed images. It excludes camera exposure, network delay and DDS backlog.

This change can alter the frames used live. It leaves sequential replay unchanged because the replay deliberately bypasses the queue. Separate tests use a controlled clock to exercise ordering, overflow and stale predecessor rejection.

### Build and check

Run the following from the package root with ROS 2 Jazzy sourced. Use a fresh launch after stopping any existing stack to avoid duplicate hardware access. The command below lists options without starting hardware.

```bash
(cd ../.. && colcon build --packages-select openvio_slam --symlink-install)
source ../../install/setup.bash
ros2 launch openvio_slam openvio_slam.launch.py --show-args
```

For the software suite use explicit collection. The standalone protocol test opens a serial port on import and must be left out of a running robot session.

```bash
OPENBLAS_NUM_THREADS=1 python3 - <<'PY'
from pathlib import Path
import openvio_slam
import pytest
files = sorted(str(p) for p in Path("tests").rglob("test_*.py")
               if p.name != "test_protocol.py")
raise SystemExit(pytest.main(["-q", *files]))
PY
```

### Final live sample

After another rebuild and estimator-only restart, the startup log confirmed one thread per pool. Chrome was connected to the controller. No drive commands were issued by the experiment. The local controller was served on loopback because the original HTTPS page timed out. That temporary server and the phone's secure relay are external to these estimator changes.

| Metric | Original live audit | Optimized live sample |
|---|---:|---:|
| VIO CPU, 100% = one logical processor | 638.65% | 56.87% |
| IMU callbacks/s | 34.8 | 99.6 |
| Processed images/s | 11.5 | 14.87 |
| Queue drops | 23.3% | 0.34% |
| Package temperature, spot reading | 98°C | 71°C |

The new 72-second pidstat sample covered normal streaming. The six monitored stack processes totaled 121.37% CPU, excluding the browser and other desktop processes. The monitored core's thermal throttle counter stayed at 8,574. The source camera ran near 15 FPS. From the first initialized counter line to the one 60 seconds later, frame count rose from 68 to 960, drops from 0 to 3 and IMU count from 812 to 6,788. Thus 3 of 895 queued frames were dropped. The sampled rolling queue P95 ranged from 1.91 to 4.87 ms. Some rolling 50-frame processing means still exceeded 20 ms. The replay mean met the goal.

Different sampling lengths, host temperature, browser load and scene content make live comparisons approximate. The queue target was met during this interval. Longer runs and different scenes may give different results. Image timestamps and IMU synchronization still need separate validation during motion.

## Commit trail

- [2eb5100](https://github.com/JaideepChouhan/openvio_slam/commit/2eb510090bf45fb7370d758412d00ced1fad2f30) · Add full-bag VIO replay and numerical regression gates
- [8054d41](https://github.com/JaideepChouhan/openvio_slam/commit/8054d412d40b4f93d9709a47f850a87128fa4e54) · Limit VIO native thread pools and document full replay comparison
- [614e33a](https://github.com/JaideepChouhan/openvio_slam/commit/614e33a1ae3b0118f19333e713e7554a7d1ba13f) · Propagate only changing covariance blocks and specialize velocity corrections
- [c9818f0](https://github.com/JaideepChouhan/openvio_slam/commit/c9818f0e5f2276619954f901614fdbcb077dd15a) · Gate triangulation early, reuse camera geometry and retire completed tracks
- [11cc310](https://github.com/JaideepChouhan/openvio_slam/commit/11cc310a658c9430b0440f38452b99e64975d725) · Batch camera error injection and reuse isotropic IMU noise matrices
- [ff5034b](https://github.com/JaideepChouhan/openvio_slam/commit/ff5034bc593a5e391d7c5bb60311f336d4e9c353) · Verify accepted visual updates under simulated motion and record live CPU measurements
- [8bfd5c7](https://github.com/JaideepChouhan/openvio_slam/commit/8bfd5c702992125ccc4d8a87cd9e90d44b7d6f92) · Preserve short camera bursts and measure bounded queue wait under live load

## 08 · Repeat with identical worker settings

After the queue deployment, repeat the final code, the reference code and the final code again, all with one worker per pool. Keep the same optimized live estimator and browser running throughout. Use the same archived reference directory from the reproduction instructions.

```bash
export OPENBLAS_NUM_THREADS=1
python3 "$bench" "$bag" "$out/first.npz" --reference "$out/ref.npz"
(cd "$out/base" && python3 "$bench" "$bag" "$out/old.npz" --reference "$out/ref.npz")
python3 "$bench" "$bag" "$out/second.npz" --reference "$out/ref.npz"
```

| In execution order | Wall s | CPU-s | IMU mean / P95 ms | Image mean / P95 ms |
|---|---:|---:|---:|---:|
| Optimized | 16.27 | 16.27 | 0.62 / 1.07 | 12.06 / 19.48 |
| Original code with one worker per pool | 26.94 | 26.90 | 1.33 / 2.35 | 17.93 / 59.06 |
| Optimized | 15.58 | 15.55 | 0.59 / 0.98 | 11.56 / 18.23 |

The two optimized passes averaged 15.91 CPU-seconds, **40.8% less CPU work** than the intervening one-worker reference. This is the more useful comparison for estimating the savings from the code changes alone. All three comparisons passed against the eight-thread reference. The small sample does not quantify variance across routes or hardware. Concurrent replay put extra load on the laptop, so live deployment figures above exclude these trials.

For a moving hardware trial, record a measured trajectory with independent reference poses and synchronized sensor timestamps. Compare the same frames, accepted constraints, pose error and CPU time on each revision. The original initialization fallback, calibration, image normalization and measurement-time alignment warrant separate correctness work before interpreting absolute accuracy.
