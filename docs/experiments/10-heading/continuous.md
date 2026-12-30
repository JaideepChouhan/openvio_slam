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

## 3. Reproduce the live state before changing it

The original timestamp mask removed 14 dropped frames. It nevertheless
reported 4,510 samples with **two wrong timestamps**. The single-threaded
replay required the right IMU bracket immediately. The live worker could
wait for the next callback. Replay lost two actual poses, counted the
initialization frame as published and included one image after the final
pose. This changed feature retirement and the history of Kalman updates.

The new `--match-odom` option uses the recorded pose stamps to identify
frames that the live worker actually processed. It defers those images
until the recorded IMU covers each corrected exposure time, preserves
stream order, excludes the initialization-only state and stops imaging at
the last recorded pose. Missing brackets and mismatched stamp sequences
fail the comparison. No pose values enter the estimator. This mode is
for reproducing estimator inputs, not measuring real-time queue capacity.

| Mode | Shared board poses | Position RMS | Final error | Attitude RMS |
|---|---:|---:|---:|---:|
| Live | 4,501 | 8.33 cm | 11.40 cm | 11.13° |
| Unmasked sequential | 4,501 | 23.68 cm | 33.65 cm | 11.40° |
| Original mask | 4,501 | 11.50 cm | 16.89 cm | 16.62° |
| Matched replay | 4,501 | 8.33 cm | 11.40 cm | 11.13° |

The table uses the intersection of all modes. On the full **4,510 live
pose stamps**, the matched baseline had zero position and quaternion
differences. World velocity agreed to 1.2 × 10⁻¹⁶ m/s after rotating
child-frame twist. Both runs fused 1,255 tracks in 77 visual batches,
including 15 limited batches. The online map can skip work under load.

Use a continuous recording starting before camera initialization. From
the repository root with Jazzy sourced, set `BAG` to the bag directory.
Keep the raw camera recording local.

```bash
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
OUT=$(mktemp -d)
RIG=config/uno_phone_rig.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$RIG" "$OUT/live.npz"
python3 tools/benchmarking/heading_audit.py "$BAG" "$OUT/paired.npz" \
  --slam-yaml config/indoor15.yaml --rig-yaml "$RIG" --warmup-ms 250 \
  --trace-map --live-mask "$OUT/live.npz" --match-odom
python3 tools/calibrate_rig.py extract "$BAG" "$OUT/corners.npz" --square-mm 23
python3 tools/benchmarking/metric_drift.py "$OUT/corners.npz" "$RIG" \
  "$OUT/live.npz" "$OUT/paired.npz" --bag "$BAG" --motion
```

## 4. Test a long stationary reference

**Rejected iteration.** Switching propagation to zero rate whenever ZUPT
reported stationary, flow fell below 0.1 px and gyro residual stayed
below 0.005 rad/s nearly eliminated hold drift. Attitude RMS worsened on
three older clips, including 4.15° → 5.07° on December 28 sideways.
Frame-to-frame quiet alone is insufficient.

**Selected iteration.** [Indoor15](../../../config/indoor15.yaml) now
enables [rest bias detection](../../../openvio_slam/constraints/rest_bias.py)
with `constraints.rest_bias_s: 3.0`. Omit that key for the old model.

1. Start at a confirmed stop with tracked features. Look for three seconds
   of quiet motion. Check up to 32 tracked pixels against a fixed image
   to catch turns that look slow between frames. Require at least 15
   survivors and median displacement below 0.35 px.
2. Screen the time-weighted mean gyro against the current bias. Require
   squared residual norm above 25 times the sum of the largest bias
   marginal variance and the stationary mean variance. This is a
   conservative change detector, not a calibrated probability test.
3. If triggered, collect a **fresh** window while using a zero-rate
   rotation model in the filter and velocity observer. Count only whole
   physical samples in this window. Require at least two thirds temporal
   coverage, test the fixed view every half second and require a second
   significant discrepancy. A single noisy window cannot replace the bias.
4. Treat the shifted bias as a new independent prior. Replace its mean and
   covariance block, clear stale cross terms and preserve the entire
   non-bias marginal including clones. With density `σ`, walk `q` and
   accumulated sample time `T`, use `σ²/T + q²T/3`, the same continuous
   window approximation as initialization. Set the observer to this
   new bias too. No past poses change.
5. Once a shift has been confirmed, subsequent long stops can use the
   stationary rotation model after confirming the fixed view again.
   During that model the attitude transition is identity, its gyro-bias
   derivative is zero and the small static noise floor remains. Normal
   propagation resumes on evidence of motion. A gyro residual above
   0.007 rad/s immediately releases the gate. Flow above 0.25 px,
   lost evidence, anchor drift and time gaps also invalidate the hold.

The model assumes the scene is fixed. Very slow motion below both gates
can still be suppressed until a later check. No absolute yaw observation
has been added. An independent rotating reference would help evaluate
these thresholds, especially with vibration or moving objects.

## 5. Matched replay on the continuous recording

| Measurement | Recorded model | New model |
|---|---:|---:|
| First 60 s world-Z change | −3.613° | −0.361° |
| Last 60 s world-Z change | +0.161° | −0.001° |
| Position RMS | 8.33 cm | 2.85 cm |
| Final position error | 11.40 cm | 2.99 cm |
| Attitude RMS | 11.13° | 7.31° |
| Replay CPU / input time | 16.52% of one core | 16.67% |
| Image handler p95 | 18.27 ms | 18.91 ms |

The filter renewed the gyro prior once, about 6.3 s after the first
published pose. The pose scores use 4,503 common board observations.
The last minute was much steadier, but attitude still missed 2°.
The raw MSCKF trajectory and the short-range metric output are different.
For example, the revised internal filter position RMS was 22.35 cm.
The table measures the metric output. The zero-rate model keeps the
two angular propagation paths consistent during a hold. It does not
make their position estimates interchangeable.

The extra image is one 640×480 grayscale reference (300 KiB), plus up to
32 two-dimensional points and fixed-size statistics. There is no new
image queue or feature extraction pass. Timings are single laptop runs
and varied with thermal throttling. Retain the 15 FPS ceiling. This is a
development comparison on a recording that informed the fix.

## 6. Earlier recordings

Compared with the previous bias model, all 15 saved arrays per run
were identical on the four December 28–29 board clips and the December
29 room repeat. This includes the pose histories, covariance, decisions
and sparse map traces. Their [earlier accuracy limitations](drift.md)
remain. In the first room run a new bias estimate appeared 51.7 s after
the first replay state. World-Z rotation over the final 15 s went from
−0.834° to −0.007°. Both versions admitted 100 map points. The room
has no external reference, so this measures stability only.

The clean software checks passed 258 Python tests, the phone frame
scheduler and the native firmware simulations. The offline
[heading audit](../../../tools/benchmarking/heading_audit.py) reports
stationary bias replacements separately from visual and velocity updates.
To reproduce the earlier estimator on the continuous input, run the same
commands from section 3 using revision [2675485](https://github.com/JaideepChouhan/openvio_slam/tree/2675485).
