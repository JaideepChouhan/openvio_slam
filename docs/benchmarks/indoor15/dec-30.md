# Indoor15 · Live validation of the heading correction

December 30, 2026 · [Targets](profile.md) · [Previous experiment](../../experiments/10-heading/continuous.md) · [Tested revision](https://github.com/JaideepChouhan/openvio_slam/tree/026d072)

**The correction improved heading on a fresh recording. Position accuracy still fails.**
During the final stationary minute the published heading changed by less
than 0.001°. The robot had already accumulated about 5.4° of heading
error. A steady ending can hide a wrong direction.

The [follow-up replay](../../experiments/11-turns/scale.md) traces the
99-frame dropout and tests the scale fix. The live results below remain
the baseline.

## Same frames, two estimators

We recorded from startup through a long hold, two right turns and returns,
three sideways cycles, three forward cycles and a final hold. Motor power
was disconnected. The phone streamed 640 × 480 at a requested 15 FPS.
The measured checkerboard had 8 × 6 inner corners and 23 mm squares.
The operator's requested distances served only as movement instructions.

| Measurement | Previous model, replay | Corrected model, live | Target |
|---|---:|---:|---:|
| First 60 s heading change | −2.784° | −0.431° | Diagnostic |
| Last 60 s heading change | −1.916° | −0.00054° | Diagnostic |
| Heading error RMS | 10.76° | 2.82° | Diagnostic |
| Full attitude error RMS | 11.36° | **4.37°** | ≤2° |
| Camera position error RMS | 6.42 cm | **7.43 cm** | ≤3 cm |
| Final camera position error | 10.95 cm | **7.31 cm** | ≤3 cm |

![Heading error falls while position error rises during the turns](dec-30-errors.png)

Shading marks approximate motion intervals. Each point uses a shared
board observation. Heading here is the world-Z component of the relative
rotation vector. Hold changes compare estimated orientations at the two
ends of a minute. Heading errors compare the estimate with the aligned
board orientation. Neither measures geographic north.

The corrected estimator renewed its gyro bias once, 6.25 s into the pose
trace. On the [December 29 development recording](../../experiments/10-heading/continuous.md#5-matched-replay-on-the-continuous-recording)
the same change reduced first-minute drift from −3.613° to −0.361°,
attitude RMS from 11.13° to 7.31° and position RMS from 8.33 to 2.85 cm
over 4,503 common observations. **The position RMS improvement did not repeat.**
Final position error improved on both recordings,
but only the earlier replay reached the 3 cm endpoint target.

## Where position first diverged

These are one-second averages starting at the indicated times after
the first pose. Position is the norm of the mean camera error vector.

| Time | Phase | Heading error, corrected | Position, previous | Position, corrected |
|---:|---|---:|---:|---:|
| 100 s | Before turns | −0.19° | 0.50 cm | 0.15 cm |
| 145 s | After turns | −0.08° | 2.64 cm | 11.27 cm |
| 200 s | After sideways motion | −0.88° | 7.24 cm | 9.57 cm |
| 260 s | After forward motion | −5.38° | 10.83 cm | 7.34 cm |

The most informative interval is **118.605–125.219 s**. In the previous
replay, the metric estimate was active for all 99 increments. In the
corrected replay, it was inactive for all 99. In that case
[MetricMotion.update](../../../openvio_slam/estimator/metric_motion.py)
adds each raw filter position increment to the published position.
The trace confirms the increments matched throughout the interval.

| IMU origin displacement over those 99 increments | World X | World Y | World Z |
|---|---:|---:|---:|
| Board reference with camera lever arm removed | −0.92 cm | +1.17 cm | −1.21 cm |
| Previous replay | −0.79 cm | +1.28 cm | −0.18 cm |
| Corrected live output | +1.33 cm | **−8.49 cm** | +0.55 cm |

That reversal accounts for about 9.7 cm of Y discrepancy over one turn
interval. It explains how the error reached the output. The trace does
not identify which scale or tracking condition caused the loss of metric
coverage. The internal MSCKF position RMS also rose from 10.38 to 13.58 cm.
Its corrected attitude RMS was 3.67°. Switching the entire output to raw
filter poses would still miss both targets.

**Next experiment.** Replay this interval with the same history, recording
the scale fit, conflict count, expiry and rejection reason at each change
of source. Separate physical propagation from filter position corrections
during fallback. Check both continuous bags before changing any threshold.
Keep the 15 FPS and feature budgets fixed.

## Reference checks and limitations

The detector found the board in 4,841 of 4,845 images. Pose and
reprojection checks retained 4,801 solutions. The median reprojection
RMS was 0.146 px. We scored 4,681 common poses across 314.3 s using
one rigid alignment over the first 0.5 s and no scale fit. This camera
reference shares images and calibration with VIO.

During the initial hold, the image angle of the first row of corners
shifted from −4.74° to −2.29° between the half-second windows at 5 and
15 s. Integrated IMU X rotation between the window centers was about
+0.05° after subtracting the initial bias. The optical axis lies close
to IMU X. The source of this disagreement is unresolved. Check the
mount, display and camera stabilization before treating the roll
component as independent evidence of estimator error.

As a sensitivity check we kept the estimator history intact and repeated
the alignment and scoring from 60 s onward. On 3,782 shared poses,
attitude RMS went from 9.94° to 3.34° and position RMS from 7.07 to
8.26 cm. The trade-off persisted. The full-run scores above remain primary.

## Live reliability and computation

| Stream | Samples | Rate | Longest timestamp interval |
|---|---:|---:|---:|
| Uno IMU | 32,721 | 99.60 Hz | 11.1 ms |
| Camera | 4,845 | 14.98 Hz | 249.2 ms |
| Odometry | 4,709 | 14.98 Hz | 282.8 ms |

There were no VIO resets. Across 165 IMU diagnostic snapshots, the
final checksum, retry, recovery and bad-event counters were zero.
Five of 4,714 images within the pose span lacked odometry (0.11%,
down from 0.31% on December 29). The queue logged five expirations
and zero overflows. Three images fell inside the longest pose gap.
The long intervals still matter for control even though mean rates passed.

The seven components ran on the AC-powered laptop. The recorder and
observer were additional work outside the CPU totals. One logical core
equals 100%. The two windows used two-second sampling.

| Window | Mean cores | p95 cores | Combined PSS | Pose age p50 / p95 |
|---|---:|---:|---:|---:|
| Dec 29, first 180 s window | 1.458 | 1.872 | 383.0 MiB | 126 / 230 ms |
| Dec 30, 180 s covering early hold, turns and sideways motion | 1.430 | 1.833 | 383.4 MiB | 125 / 220 ms |
| Dec 30, 120 s covering forward motion and rest | 1.420 | 1.792 | 384.4 MiB | 127 / 222 ms |

VIO averaged 58.78% and 59.35% of one core. The dashboard used 45.32%
and 43.29%, and the IMU node used 22.02% and 22.15%. The highest sampled
temperature was 74 °C. The package throttle counter stayed at zero.
Hand paths and host load varied across runs. These timings cannot
establish a speedup or predict [Raspberry Pi performance](../raspberry-pi/budget.md).

Live VIO reported 82 visual batches, 3 rejected, 15 limited and 1,211
fused tracks. The live map ended at 898 points. Corrected replay retained
1,308 points and at least 22 active tracks per pose. The map count stayed
constant in each 60 s hold. Live mapping skips work under load, so replay
map counts do not measure live throughput or depth accuracy.

After the bag closed, the dashboard process exited with a ROS subscription
conversion error during SIGINT. The VIO and IMU nodes exited cleanly.
The USB device and listening ports were released. The shutdown error
remains open.

## Reproduction

Follow the [continuous replay instructions](../../experiments/10-heading/continuous.md#3-reproduce-the-live-state-before-changing-it)
in separate clean exports of [2675485](https://github.com/JaideepChouhan/openvio_slam/tree/2675485)
and [026d072](https://github.com/JaideepChouhan/openvio_slam/tree/026d072).
Keep the same recording, live stamp mask, calibration, 250 ms warmup and
single-thread settings. Use each revision's Indoor15 profile. Pass both
outputs and the live trace to the same metric report.

The corrected replay reproduced all 4,709 live timestamps, positions
and quaternions exactly. After converting the ROS twist to world axes,
the largest component difference was below 10⁻¹⁵ m/s. Replay used
14.74% of one core per second of input with a 16.50 ms p95 image
handler time, versus 15.44% and 17.29 ms previously. These are single
offline measurements. Matching the live timestamps deliberately removes
queue scheduling from the comparison.

For the turn check, subtract the first image timestamp from each
`image_ns` and select increments ending in (118.605, 125.220] seconds.
Check `metric_active` at each right endpoint and difference the first
three columns of `states` and `filter_states`. For the board displacement,
use the IMU origin calculation in
[metric_drift.py](../../../tools/benchmarking/metric_drift.py).
Raw recordings and camera frames stay local.
