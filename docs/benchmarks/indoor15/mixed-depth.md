# How a missed heading correction became sideways drift

January 2, 2027 · [Indoor15 limits](profile.md) · [Previous validation](validation.md) · [Estimator code](../../../openvio_slam/estimator/attitude_anchor.py)

**The blue-box run now meets all three pose targets.** On the same 39 cm
recording, position RMS dropped from 4.41 to 2.17 cm, final error from
7.95 to 1.62 cm, and attitude RMS from 3.14° to 1.31°. The 36 cm control
also improved. The distances identify where the objects started. The
two recordings differ in texture, viewpoint and hand motion as well.

![Position and attitude errors over time for the blue box and printed face, before and after changing the reference plane fit](mixed-depth.png)

## Where the estimates separated

The [original ROS replay](validation.md) delivered every pose after startup
on AC power and still ended 7.95 cm off. We kept the same inputs and
compared the filter, published pose and independent checkerboard solution.
The raw filter actually had **less** attitude error on the failing 39 cm
run (3.14° RMS) than on the passing 36 cm control (3.90° RMS). What
differed was the correction applied to the published pose.

A lateral shift moves near and far image points by different amounts.
The original [reference check](../../experiments/10-heading/orientation.md)
required 65% of bidirectional matches to agree on one plane. At 39 cm it
lost support when the robot moved. One late check had 72 surviving matches,
of which 29 supported a plane with a median residual of 0.23 pixels at
thumbnail resolution. It needed 47. The estimator held its last correction
while the underlying filter continued drifting.

Over seconds 61–77 of that run, the original error about the initial camera
Y axis averaged about 5.7°. The lateral error averaged about −8 cm. To see
why they track each other, a small rotation of 5.7° at an effective depth
of 0.8 m accounts for roughly 8 cm of apparent sideways displacement.
The [motion model](../../../openvio_slam/estimator/metric_motion.py) uses
attitude in the optical-axis correction, camera offset and view alignment.
That calculation illustrates the ambiguity. It does not prove that every
centimetre came from a single term.

## What we tested

We cached the same reference matches and replayed the output correction
with the same IMU and filter states. Dropping the support threshold to 35%
alone helped the 39 cm case, but **doubled the December 29 forward final
error from 4.14 to 8.36 cm**. A check based on epipolar distance alone
also missed useful corrections. We discarded both approaches.

The new fit reuses the original 320 × 240 thumbnail correspondences.
The inlier tests below use pixels at that resolution. Column ratio means
the larger divided by the smaller singular value of the first two columns
of the calibrated homography.

| Fit | RANSAC tolerance | Minimum support | Median residual | Maximum column ratio |
|---|---:|---|---:|---:|
| Original dominant plane | 1.2 px | 18 and 65% | 0.5 px | 1.05 |
| Smaller group in the same fit | 1.2 px | 24 and one third | 0.3 px | 1.025 |
| One retry after rejection | 0.6 px | 18 and one third | 0.3 px | 1.05 |

The retry can separate planes that a wider pixel tolerance mixed together.
Each fit has a 150-iteration ceiling. A usable first result ends the search.
Both paths check image spread, displacement and handedness. Two consecutive
attitude observations must agree within 2° before slewing the correction.
The existing gravity-based pitch policy and 3°/s correction limit remain
in place. This adds no image pyramid, tracker, worker or persistent map state.

The new bounds are engineering choices evaluated on these development
recordings. A moving planar object or tilted surface can still produce a
misleading fit. The output can shift as a correction settles while the
robot is stationary, visible around 65 seconds on the blue-box run. A
controller must account for this before using the position for driving.

## Regression results

The table compares [the previous revision](https://github.com/JaideepChouhan/openvio_slam/tree/be1fe1c)
with the new fit on 17,754 common board timestamps. **Eight of ten runs
pass, up from six.** Every previous pass still passes. Position RMS and
final error must each be at most 3 cm, and 3D attitude RMS at most 2°.
Pass decisions use unrounded values. The [CSV](mixed-depth.csv) includes
per-recording processing time, observations and resets.

| Recording | Position RMS cm | Final cm | Attitude RMS ° | New result |
|---|---:|---:|---:|---|
| Dec 27 original | 1.59 → 1.59 | 1.54 → 1.54 | 1.35 → 1.35 | Pass |
| Dec 28 sideways | 1.56 → 1.54 | 1.60 → 1.60 | 1.35 → 1.32 | Pass |
| Dec 28 forward | 1.82 → 1.68 | 1.21 → 1.21 | 1.70 → 1.65 | Pass |
| Dec 29 sideways | 2.41 → 2.34 | 1.13 → 0.98 | 3.31 → 2.12 | Miss |
| Dec 29 forward | 3.59 → 2.65 | 4.14 → 2.82 | 2.70 → 1.81 | Pass |
| Dec 29 continuous | 1.53 → 1.39 | 0.54 → 0.54 | 1.42 → 1.09 | Pass |
| Dec 30 continuous | 1.67 → 1.42 | 1.09 → 1.09 | 1.18 → 1.17 | Pass |
| Jan 1 blue 39 cm | 4.41 → 2.17 | 7.95 → 1.62 | 3.14 → 1.31 | Pass |
| Jan 1 print 51 cm | 3.15 → 2.39 | 6.62 → 4.43 | 2.13 → 1.63 | Miss |
| Jan 1 print 36 cm | 2.57 → 1.75 | 2.24 → 2.24 | 1.27 → 0.88 | Pass |

On the December 29 sideways clip, attitude RMS still exceeds 2°.
On the 51 cm clip, final error still exceeds 3 cm. The last consistent
reference correction there arrived at 49.3 s in a 62.6 s trajectory.
The 39 cm run previously stopped producing consistent corrections at
33.7 s. Now it produces them up to 77.3 s. Total consistent checks
increased from 100 to 133 on that run and from 141 to 168 at 36 cm.

### Independent room check and measured depths

The eleventh recording uses [ruler stops in a room](room-stops.md).
Stop RMS **worsened from 2.21 to 2.38 cm**. Mean absolute error over
the six legs improved from 1.61 to 1.53 cm. Final return error stayed
at 1.06 cm. Sparse admissions went from 56 to 67. There were still zero
accepted MSCKF feature constraints and no external angle reference here.
This single route cannot establish general multi-depth accuracy.

| Face | Scored points | Occupied cells of 16 | Median depth error | p90 depth error |
|---|---:|---:|---:|---:|
| Blue 39 cm | 41 → 41 | 13 → 13 | 5.06% → 5.07% | 9.66% → 9.66% |
| Print 51 cm | 72 → 72 | 15 → 15 | 8.65% → 8.65% | 13.73% → 13.73% |
| Print 36 cm | 140 → 139 | 15 → 15 | 7.85% → 7.83% | 18.98% → 18.78% |

These are absolute relative errors after revision, pooled per recording
using the [same measured faces](objects.md). Sparse admissions across
all eleven runs fell from 11,721 to 11,677. Each recorded view can
contribute observations of the same surface. Point counts do not measure
distinct physical landmarks.

## Computation on the laptop

We alternated the original and revised fits on identical cached pairs,
timing only the fit on the calling thread. This separates the algorithm
change from image transport, optical flow and filter work. Fits occur at
most once every 300 ms. Per-output costs divide total fit CPU by the
number of published frames, including frames between checks.

| Recording | Matched checks | Mean CPU per output | p95 CPU per check |
|---|---:|---:|---:|
| 39 cm | 232 | 0.190 → 0.319 ms | 2.11 → 4.20 ms |
| 36 cm | 214 | 0.135 → 0.193 ms | 1.95 → 3.12 ms |
| 51 cm | 187 | 0.201 → 0.413 ms | 2.22 → 4.84 ms |

Across these three runs and the four short December 28–29 clips, the
extra fit cost ranged from 0.035 to 0.314 ms per output. It peaked on
the December 29 forward recording. The extra cost is concentrated on
frames where the original plane was difficult to resolve.

The sequential AC replays used 10.60 ms of process CPU per sample.
Per-recording p95 service times were 16.4–19.6 ms. Two of 21,086 timed
outputs exceeded 66.67 ms. The i7-8650U reached 100 °C and the package
throttle counter advanced during sustained replay. The previous sequential
runs were on battery. Comparing those total times would confound the code
change with power and thermal state.

### Paced replay at 15 FPS

Replaying the 39 cm bag at camera cadence on AC gave the same updated
trace byte for byte as the unpaced pass. Both AC timing runs used one
OpenCV and one BLAS thread on the laptop. A single repeat cannot resolve
a sub-millisecond speed difference.

| 39 cm paced replay | Previous | Updated |
|---|---:|---:|
| Process CPU per sample | 26.51 ms | 26.78 ms |
| Service p95 | 44.87 ms | 44.47 ms |
| Service p99 | 51.50 ms | 51.92 ms |
| Over 66.67 ms | 1 / 1,164 | 2 / 1,164 |
| Maximum | 79.74 ms | 70.11 ms |

All eleven sequential replays preserved the original timestamps, feature
counts, raw filter states, final covariance, visual constraint decisions,
scale activation and visual velocity samples. The four synchronization
rejections remained unchanged. There were zero resets and the combined
active track count stayed at or below 80. The attitude reference continues
to use a separate set of up to 80 thumbnail corners every 300 ms. The
published trajectory and sparse map can change even with an unchanged
filter. This addresses a missed output correction. Residual heading drift
inside the MSCKF remains a separate problem.

### ROS transport check

In the separate ROS worker replay, the 39 cm trajectory covered 77.54 s
at 15.00 Hz. Every one of the 1,164 camera stamps between first and last
pose had a corresponding output, with zero worker drops. Pose age p95
was 183.7 ms (previously 183.4 ms), below the 250 ms target. Maximum age
was 321.6 ms. Position RMS was 2.17 cm, final error 1.63 cm and attitude
RMS 1.31°. The ROS worker still logged `ExternalShutdownException` during
intentional shutdown after the trace was saved.

The package throttle counter stayed flat during both real-time tests.
Peak sampled temperatures were 74 °C for the paced test and 72 °C for
the ROS run. These laptop replays exclude the phone, live sensor drivers
and dashboard. A [Raspberry Pi 5 run](../raspberry-pi/budget.md) is still
needed to measure sustained CPU, memory and timing on the target hardware.

## Repeating the comparison

Use the [local recordings guide](../README.md) with ROS 2 Jazzy and the
same private 640 × 480 bags in both revisions. For each checkout, set
`BAG` to the ROS bag directory and `TRACE` to a distinct output path
ending in `.npz`. Run from the checkout root.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
python3 tools/benchmarking/profile_mapping.py "$BAG" "$TRACE" \
  --cv 1 --warmup-ms 250 --trace-map \
  --slam-yaml config/indoor15.yaml --rig-yaml config/uno_phone_rig.yaml
```

Add `--match-odom --live-mask "$LIVE"` for the two continuous board
recordings and the room route, with the corresponding live trace.
Use `--pace-15fps` separately for camera cadence. For the ROS check,
run `tools/benchmarking/queue_stress.py worker --stall-ms 0` and
`tools/benchmarking/queue_stress.py source --no-split-imu "$BAG" "$OUT"` as separate
Python processes in an isolated ROS domain with one OpenCV thread.
The source preserves recorded arrival intervals. It can expose queue
losses that the sequential harness cannot.

For a board recording, use the same extracted corner cache in both
revisions. Compare the two traces from one checkout.

```bash
python3 tools/benchmarking/metric_drift.py "$CORNERS" config/uno_phone_rig.yaml \
  "$BEFORE" "$AFTER" --bag "$BAG" --motion
```

Use exact common image timestamps, a rigid alignment over the first
0.5 s, and the norm of the mean displacement error over the last 0.5 s.
There is no fitted scale. The board was visible to tracking. Its dimensions
and reference poses were used only for scoring. These are development
recordings, so the next check should use a new scene with measured stops.

## Verification

The [estimator change and regression tests](https://github.com/JaideepChouhan/openvio_slam/commit/63bc14383bcae4dce38c3f383eabca876940cf6c)
passed 337 Python tests from a clean staged export and 339 in the working
copy, which also contained local calibration and replay edits. The optional
extra replay frame limit was unset. The phone scheduler, firmware simulations,
Markdown links, ROS package build and launch argument check passed.
