# Indoor15 heading across stops and turns

December 29, 2026 · [Recorded version](https://github.com/JaideepChouhan/openvio_slam/tree/722d9d4) · [Previous bias study](drift.md) · [Indoor15 targets](../../benchmarks/indoor15/profile.md)

## 1. Live baseline with uninterrupted history

The previous board clips started after initialization. This time the MCAP
recorder started **before the first image**. We kept the estimator running
through an initial stationary period, two right turns and returns, three
sideways cycles, three forward cycles and a final stationary minute. The
phone stayed in its calibrated mount. The laptop ran on AC with the
dashboard connected. Motor power stayed off. Requested hand motion distances
are instructions only.

| Observed stream | Count | Rate | Longest header interval |
|---|---:|---:|---:|
| Uno IMU | 31,069 | 99.61 Hz | 11.1 ms |
| Phone via camera bridge | 4,629 | 14.97 Hz | 211.5 ms |
| Published odometry | 4,510 | 14.94 Hz | 359.4 ms |

No VIO reset occurred. Across 156 diagnostic snapshots, final checksum,
retry, full recovery and malformed event counters were zero. Of 4,524
images within the pose span, 14 lacked a pose (0.31%). The queue logged
two overflows and twelve expirations. Images before initialization and
after the last pose are outside this statistic.

Over a 180 s window covering the initial hold, turns and sideways motion,
the seven components averaged **145.78% CPU** (one logical core = 100%).
VIO used 60.98%, dashboard 43.81%, IMU 22.78%, camera bridge 9.57%,
rosbridge 6.12%, phone relay 2.31% and transforms 0.22%. Combined PSS
was 382.97 MiB. Pose age was 126 ms median and 230 ms p95. The recorder
and observer were additional load outside that CPU total. This window
excludes the forward cycles. Pi measurements are pending.

We detected the 8×6 inner-corner board in 4,618 images. With 23 mm squares,
one initial rigid alignment, no scale fit and 4,503 common poses, the
[board analysis](../../../tools/benchmarking/metric_drift.py) measured
**8.33 cm position RMS, 11.40 cm final error and 11.13° attitude RMS**.
The camera-based reference shares calibration and images with VIO.

## 2. Why the final minute alone is misleading

Over the first minute of published odometry the world-Z rotation changed
by **−3.61°**. There were zero visual batches during this hold. The initial
Z bias estimate was about +0.094°/s. The stationary gyro averaged +0.049°/s
at recording seconds 10–20 and +0.016°/s at seconds 60–70. Integrating
that mismatch can rotate an otherwise stationary estimate. The last
60 seconds had a much smaller rate of **+0.00268°/s**. The absolute
heading accumulated earlier was still wrong. These readings establish a
changing residual rate. They do not isolate temperature, mounting or any
other physical cause.

A zero-velocity correction observes linear velocity. Even perfect zero
velocity leaves rotation about gravity unobserved. The next experiment
checks whether stricter visual and inertial stop evidence can support a
zero-angular-rate model while preserving genuine motion.
