# Indoor15 motion and metric drift

## Where the motion went

The robot could end near its starting position simply by estimating too
little motion in both directions. Measure displacement during motion as
well as the final error. These tests use the [Indoor15](../../benchmarks/indoor15/profile.md)
recordings and the IMU-anchored [frame-selection baseline](../09-frames/selection.md)
at `d539697`. Only the native clip was recorded at the 15 FPS setting.
Both older clips were paced down to 15 Hz. All use 250 ms warmup.

The 23 mm checkerboard gives an image-based reference. Use one startup
rigid alignment without fitting scale. Evaluate camera position over the
whole trace. Separately, transform the reference to the IMU origin using
the rotating lens offset. On timestamps shared by all compared traces,
take disjoint intervals ending at the first sample at least 0.7 s later.
Exclude gaps over 300 ms and reference speeds at or below 3 cm/s.
For each interval compute mean velocity from position change and separately
from the time integral of the reported velocity using right endpoints.
Gain is the sum of predicted and reference dot products divided by the
sum of squared reference speeds. One is ideal. Direction errors also
reduce gain, so pair this measure with vector RMSE.

| Input | Moving intervals | Pose gain | Velocity gain | Position RMS | Final | Attitude RMS |
|---|---:|---:|---:|---:|---:|---:|
| Native sideways | 17 | 0.297 | 0.326 | 7.16 cm | 7.25 cm | 1.63° |
| Older sideways | 24 | 0.425 | 0.456 | 4.06 cm | 4.04 cm | 3.29° |
| Forward and back | 31 | 0.313 | 0.210 | 22.36 cm | 26.11 cm | 1.51° |

The main failure is weak translation during real movement. On the forward
run, about 7.5 s after initialization, the reference camera had advanced
about 19 cm. The filter reported about 2 cm. During seconds 4–5, 32% of
physical IMU steps applied a zero-velocity prior despite no confirmed
stationary steps. Small per-frame flow near the optical axis can coexist
with substantial forward travel. At 100 Hz several velocity corrections
can use evidence from one image. The existing gyro-compensated flow and
specific-force observer reported velocity on a diagnostic topic. Neither
odometry nor the display cloud used its metric information.

### Controlled changes

Each row starts from the same filter and input stamps. Values are full
camera position RMS in cm.

| Change | Native | Sideways | Forward |
|---|---:|---:|---:|
| Unchanged | 7.16 | 4.06 | 22.36 |
| Suppress MSCKF feature corrections only | 7.29 | 3.61 | 23.08 |
| Lower the zero-velocity flow threshold from 1 to 0.5 px | 20.16 | 7.33 | 76.03 |
| Move observer calibration to the IMU, enable endpoint force and gravity conditioning together | 5.64 | 3.52 | 20.15 |

The motion deficit persists without feature corrections. Removing more
velocity constraints lets inertial error grow rapidly. The calibration
experiment changed three settings together and cannot distinguish them.
These results do not identify a single faulty Kalman equation. They
motivate testing the existing flow scale directly while preserving the
filter for comparison.

To repeat the audit, follow the [replay instructions](../09-frames/selection.md)
using the corresponding checkout and local recordings. Add `--trace-zupt`
to the replay. Use `--control no-visual` for the feature ablation. The
recordings and phone images stay local.

```bash
python3 tools/benchmarking/metric_drift.py "$CACHE" config/uno_phone_rig.yaml \
  baseline.npz candidate.npz --bag "$BAG" --motion
```

## Experimental short-range output

Enabled in [Indoor15](../../../config/indoor15.yaml) only. The standard profile
keeps filter odometry. Keep the phone at 15 FPS, the original rigid mount,
the calibrated time shift, 640×480, 80 active features, 12 clones and one
thread each for OpenCV and BLAS. No checkerboard coordinates, distances
or future observations enter the estimator.

### What changed

1. **Align acceleration to attitude.** Each IMU step carries its right
   endpoint. Enable the existing endpoint force rotation and corresponding
   state transition. This choice alone leaves substantial drift.
2. **Use short blocks while acquiring scale.** Reuse the existing
   [observer](../07-motion/visual-velocity.md). The first usable fit needs multiple
   changes of velocity seen by both KLT and the accelerometer. Start with
   0.30 s blocks, then use 0.70 s for stability. Native, older sideways
   and forward first fits moved from 5.20, 10.34 and 7.42 s to 4.73,
   9.74 and 4.81 s after filter initialization. The observer accounts
   for unequal durations across the transition.
3. **Propagate displacement on accepted pairs.** For camera displacement
   divided by depth, multiply by the previous relative depth and rotate
   into the initial IMU frame. Track relative depth through expansion.
   Recover metric displacement using the accepted initial-depth estimate.
   Subtract the change in the rotated camera offset to recover body motion.
   Use the measured interval for twist. Pose alignment corrections do
   not enter twist.
4. **Limit corrections.** Before the first fit use filter output. Keep a
   three-vector sum of valid displacements so a later fit can account
   for early motion. Re-anchor after missing support, lost active scale,
   conflicting evidence, a displacement larger than one reference depth
   or 15 s of inactive accumulation. Rate-limit alignment to 5 cm/s
   with a 0.5 s time constant. A direct switch to the original 0.7 s
   fit had produced an approximately 18 cm forward discontinuity.
5. **Handle attitude disagreement explicitly.** After activation, move
   one third of the way from filter attitude toward the independently
   propagated gyro attitude on SO(3), capped at 2° from the filter. Keep
   this correction through translation fallback. Approximate the apparent
   displacement of an on-axis point from the remaining attitude difference
   and apply half that correction to the position target. Both weights
   are empirical. The two paths share IMU data. Neither supplies an
   independent heading measurement.
6. **Keep one scale within a display track.** Reconstruct a local window
   of gyro-relative rotations and normalized camera centers. At triangulation
   apply one current scale and anchor it to the published camera pose.
   Independently correcting each past pose made the scale vary inside a
   single baseline. In a controlled comparison before the attitude change,
   the forward median depth error fell from 13.51% to 3.58% and the scored
   count rose from 51 to 107. The existing admission and queue checks stay
   in place. The display cloud can contain repeated observations.

[MetricMotion](../../../openvio_slam/estimator/metric_motion.py) supplies odometry,
TF, path and display geometry. It never writes these estimates into the
filter. Reusing the same tracks as another independent measurement would
double-count evidence. Replay stores published kinematics in `states`,
the underlying filter in `filter_states` and translation selection in
`metric_active`. Covariance, bias and Kalman diagnostics belong to the
filter. There is no calibrated output uncertainty for the combined pose.

Scale needs a valid pair, a supported fit, no repeated conflicts and
fresh excitation within 15 s. A failed block or missing pair drops the
scale. An out-of-range scene or lost support uses filter increments,
preserving the current position offset. Large filter corrections during
fallback remain possible. The 1.50 m ceiling limits use of the estimated
dominant depth. The observer requires depth over 0.10 m. Individual map
points still need 0.35–1.50 m. Using 0.35 m as the motion cutoff caused
repeated switches and an 8.63 cm forward step in an early trial. Always
using 0.30 s blocks with the corrected cutoff still gave 3.62 cm final
forward error. Keep both durations.

## Replay results

December 28, 2026. One alignment over the first half-second. Final error
is the norm of the mean error vector over the last half-second. The full
trajectory includes initialization fallback and scale loss. Identical
source stamps for each before/after pair. The loss mask removes the
images missing from the previous live odometry trace.

| Test | Common poses | Position RMS, cm | Final, cm | Attitude RMS | Pose gain |
|---|---:|---:|---:|---:|---:|
| Native 15 FPS | 769 | 7.16 → 1.50 | 7.25 → 1.06 | 1.63° → 1.40° | 0.297 → 0.995 |
| Native with loss mask | 753 | 5.20 → 1.70 | 2.74 → 1.56 | 2.13° → 1.66° | 0.342 → 1.002 |
| Older sideways | 767 | 4.06 → 1.56 | 4.04 → 0.94 | 3.29° → 1.69° | 0.425 → 1.119 |
| Forward and back | 767 | 22.36 → 2.69 | 26.11 → 2.67 | 1.51° → 1.79° | 0.313 → 0.943 |
| Additional stop-and-go | 721 | 9.13 → 6.59 | 11.87 → 10.98 | 14.04° → 10.07° | 0.472 → 0.859 |
| Additional large rotations | 992 | 123.41 → 7.12 | 138.82 → 8.88 | 4.46° → 7.02° | 0.579 → 0.862 |

On the original `525c654` sampling, the common subsets differ. Native
position RMS fell from 4.77 to 1.51 cm over 762 matches, older sideways
from 3.97 to 1.59 cm over 646, and forward from 28.68 to 2.68 cm over 633.

The underlying endpoint-force filter alone still had 7.94, 3.94 and
25.83 cm position RMS on native, sideways and forward runs. **The gain
is in the published estimate. Raw MSCKF drift remains unresolved.**
Velocity vector RMSE over moving intervals fell from 5.60 to 1.92,
3.66 to 1.59 and 8.46 to 1.37 cm/s respectively. Velocity gains were
1.003, 1.123 and 0.932. The largest single published body steps on these
three runs were 1.53, 1.11 and 1.39 cm.

### Depth and limits of the evidence

| Input | Admitted, before → after | Board points, before → after | Median absolute depth error | New p90 |
|---|---:|---:|---:|---:|
| Native | 305 → 1196 | 134 → 462 | 29.84% → 1.70% | 5.50% |
| Sideways | 238 → 1256 | 61 → 438 | 30.73% → 1.72% | 3.21% |
| Forward | 39 → 391 | 9 → 107 | 73.07% → 3.58% | 6.43% |
| Stop-and-go | 636 → 1312 | 209 → 425 | 20.10% → 2.50% | 8.76% |
| Large rotations | 60 → 1461 | 31 → 296 | 17.25% → 11.77% | 17.86% |

The original forward depth sample had only nine points. The sets of
admitted rays change between runs. The camera, board and calibration
are shared with the reference. A dominant front-facing surface suits
the flow model and can make local depth look excellent even when the
global trajectory drifts. These results cannot certify natural-scene
scale, an entire distance band, or independent map accuracy.

The three development recordings meet the 3 cm RMS, 3 cm final and 2°
attitude thresholds in replay. **Both additional recordings fail.**
They were checked after selecting the output parameters. On stop-and-go,
the filter rotation error about world Z alone reached 11.62° RMS versus
2.29° for the startup-bias gyro. On large rotations it was 7.64° versus
4.96°. The bounded attitude correction cannot recover absolute heading.
Forward attitude and large-rotation attitude regressed against the
previous filter. The next check should isolate heading and gyro bias
at stops before increasing frame rate.

The stationary clip produced zero map points and no scale activation.
Peak body position remained 2.25 cm. The unmeasured room also never
activated the metric output. It admitted 109 points versus 112 and showed
a 14.2 cm maximum single body step during fallback. It cannot establish
metric improvement. Keep this profile experimental and off autonomous
control.

## Compute and repeatability

Matched serial replays on the i7-8650U laptop with map and stop tracing.
One timing pair per input, alternating control then candidate. CPU is
process time divided by recording duration as a percentage of one logical
core. These timings include the estimator and ROS publication calls and
exclude loading the MCAP, phone, network, dashboard and live queueing.

| Input | Output Hz | Image p95 ms, old → new | One-core CPU, old → new | Flow-active poses |
|---|---:|---:|---:|---:|
| Native | 14.97 | 25.77 → 20.36 | 17.8% → 13.7% | 593 / 769 |
| Sideways | 14.96 | 21.93 → 25.82 | 15.1% → 16.6% | 617 / 769 |
| Forward | 14.93 | 16.84 → 17.51 | 13.6% → 13.7% | 614 / 767 |

Timing varies with host load. There is no consistent CPU saving. In a
separate native replay, thread CPU timers around 768 motion updates and
153 camera-window constructions measured 113.43 and 17.97 ms total.
Together they cost about 0.17 ms per initialized interval. This isolates
these functions only. It excludes the cost of triangulating more points.
No second image pass or larger image queue was added. The additional
local history holds at most 12 rotations and centers. Admissions still
share the existing 8,000-point ring. A Raspberry Pi test is outstanding.

All three recordings gave identical saved arrays at 0, 125 and 250 ms
warmup. A clean staged native replay matched as well. No estimator
resets occurred. At 250 ms, one native, two older sideways and one
forward image lacked a right IMU bracket in each version. Offline
verification passed 221 Python tests and the phone FPS JavaScript test.
The hardware serial protocol test was excluded. The ROS workspace
rebuilt with symlink install and the installed module imported correctly.

### Reproduce

Use the original local MCAP directory in `BAG` and its board extraction
in `CACHE`. Source ROS 2 Jazzy and the workspace and run from the
repository root. Use the same rig, warmup and trace flags for both
versions. For the previous control, run the replay in a clean checkout of
`d539697` with its own Indoor15 profile and name the output `baseline.npz`.
Use the current checkout for both reports.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
rig=config/uno_phone_rig.yaml
python3 tools/benchmark_vio.py "$BAG" candidate.npz --warmup-ms 250 \
  --rig-yaml "$rig" --slam-yaml config/indoor15.yaml --trace-map --trace-zupt
python3 tools/benchmarking/metric_drift.py "$CACHE" "$rig" baseline.npz candidate.npz \
  --bag "$BAG" --motion
python3 tools/benchmarking/indoor_report.py candidate.npz --cache "$CACHE" --bag "$BAG"
```

For the native loss test, add `--live-mask online.npz` as described in
[frame selection](../09-frames/selection.md). This removes recorded poses by
timestamp and cannot simulate every live delay. To isolate the output
layer on the current endpoint filter, disable `constraints.confirm_stops`
and set `align_heading`, `view_recovery`, `metric_motion`, `attitude_anchor` and
`position_anchor` to false under `estimator` in a profile copy or inspect
`filter_states` in the same replay.
Keep the [Indoor15 acceptance plan](../../benchmarks/indoor15/profile.md) at 15 FPS. An independent
measured room trajectory and a live Pi run are still required.
