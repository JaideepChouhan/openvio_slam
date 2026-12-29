# Indoor15 heading drift and gyro bias

December 29, 2026 · [Starting revision](https://github.com/JaideepChouhan/openvio_slam/tree/f91f7be) · [Previous live benchmark](../../benchmarks/indoor15/dec-29.md)

## How a bad motion update survives a stop

At rest, a velocity observation constrains translation. It does not
measure angular rate. If the filter learns a false gyro bias during a
turn, propagation continues subtracting that bias at the next stop.
Yaw has no absolute reference here.

We measured changes in body Z gyro bias before and after each visual
batch and each zero-velocity update. The motion recordings use the same
15 FPS profile and 250 ms replay warmup. Values below are sums of actual
changes, in degrees per second. They include cross-covariance effects.

| Replay | Visual contribution | Zero-velocity contribution | Net change |
|---|---:|---:|---:|
| Dec 28 forward, original | +0.63776 | −0.02915 | +0.60861 |
| Dec 28 forward, revised | +0.00048 | −0.00062 | −0.00014 |
| Dec 29 sideways, original | −0.23943 | +0.00149 | −0.23794 |
| Dec 29 sideways, revised | −0.00010 | +0.00003 | −0.00007 |

For example, the original Dec 28 forward replay ended with a mean
estimated Z bias of +0.551°/s against a measured −0.065°/s during the
last 15 seconds. Rotating the mean gyro minus estimated bias to world
axes predicts −0.618°/s about vertical. The filter drifted −0.617°/s.
The net bias changes even have different signs across clips. A fixed
yaw offset would fail this test.

This identifies the source of persistent rotation in those replays.
The old live recording started after initialization and omitted earlier
movement. It has published poses without the live bias or covariance.
Its exact first offending correction cannot be reconstructed.

## Separate the two noise assumptions

The old filter used the same 0.005 rad/s/√Hz for both motion propagation
and the noise of a stationary gyro average. In a three-second stationary
average that gives about 0.165°/s prior standard deviation per axis.
That allowed motion residuals to move a well-measured bias substantially.

We decoded the [Uno captures](../06-reliability/wiring.md) using
[imu_report.py](../../../tools/diagnostics/imu_report.py). For each axis we formed disjoint
means of m consecutive rate samples. At T = m / 99.61 seconds, let
A² be half the mean squared difference of adjacent block means.
For white rate noise the equivalent density is A√T. For pure bias
random walk the equivalent driving density is A√(3/T). These are
single-component estimates, so short records and mixed noise limit
their interpretation.

* The new-lead rest window from 5 to 65 s gave 0.000108–0.000117
  rad/s/√Hz across axes at m = 100.
* A quiet interval from 100 to 760 s in the older secured-lead capture
  gave 0.000104–0.000116 at m = 100. At m = 3000 the equivalent walk
  was 0.000011–0.000014 rad/s²/√Hz. Only 22 full blocks fit.

We chose conservative rounded parameters for this rig.
[Indoor15](../../../config/indoor15.yaml) uses a static density of 0.00015 and
a walk of 0.00002. The original propagation density remains 0.005 to
allow for errors during motion. These values do not constitute a full
sensor characterization under powered vibration.

The [filter](../../../openvio_slam/estimator/msckf.py) sets the initial bias
variance to `static_gyro_noise² / T + gyro_bias_walk² × (T/3 + age)`.
Age is the time from averaging to camera confirmation. At T = 3 s and
age = 0.5 s the revised standard deviation is 0.0052°/s. The mean,
Joseph corrections, clone correlations and 100 Hz propagation are
preserved. Profiles omitting the new setting inherit their gyro noise.
The live status log now includes the three bias estimates in degrees/s.

## Paired replay results

Each row compares the old and revised estimator on identical inputs.
The camera reference uses the 23 mm board, one initial rigid alignment,
the rotating camera offset and no fitted scale. Only exact common stamps
are scored. The last column measures published world-Z drift over the
last 15 seconds at rest.

| Clip | Poses | Position RMS cm | Final error cm | Attitude RMS ° | Hold °/s |
|---|---:|---:|---:|---:|---:|
| Dec 28 sideways | 1,517 | 5.94 → 4.92 | 8.36 → 6.89 | 6.12 → 4.15 | −0.0233 → +0.0112 |
| Dec 28 forward | 1,039 | 17.71 → 5.32 | 26.08 → 7.24 | 26.66 → 3.68 | −0.6174 → −0.0073 |
| Dec 29 sideways | 1,031 | 5.40 → 2.71 | 8.31 → 3.10 | 5.58 → 3.61 | +0.2409 → +0.0088 |
| Dec 29 forward | 1,037 | 3.10 → 3.59 | 3.51 → 4.15 | 1.27 → 2.72 | +0.0033 → −0.0207 |

**Regression.** Dec 29 forward worsened on all four measures. The largest
absolute hold rate across the suite fell by 96.7%, but the change did
not improve every recording. No row cleared all the 3 cm RMS, 3 cm
final and 2° attitude thresholds. These four recordings were used for
development. The checkerboard shares the camera and calibration with
the estimator.

The revised sequential replay took 15.54–16.37% of one laptop core
on the board files. Image handler p95 was 17.94–20.07 ms, compared with
16.25–21.73 ms across the original board and room replays. The two
new-wiring room clips took 19.7 and 16.4 ms p95 with the change. These
are single timing samples, excluding transport and other ROS processes.
The laptop throttled during extended testing. No Pi timing claim follows.
The change adds no per-frame solve, feature, clone or buffered image.

## Checkpoint before live validation

A separate experimental stop correction used individual unsplit
gyro samples after sustained low motion as zero-rate observations.
It lowered the absolute hold rates but increased attitude RMS on all
four clips relative to the revised model. It is excluded from the
installed change. Lowering propagation noise to 0.0002 alongside the
walk change also produced mixed results (4.19° on Dec 29 sideways).

The package built successfully and 38 focused tests passed. Live
validation of the revised model is pending. Resume with a continuous
15 FPS recording starting before initialization. Include a still hold,
a turn, sideways and forward cycles and a final hold without resetting.
Check the live bias log, published orientation and matched replays.
Keep motor power off.

For an offline correction breakdown use the same arguments as
[benchmark_vio](../../../tools/benchmark_vio.py) with
[heading_audit](../../../tools/benchmarking/heading_audit.py) as the entry point. For example,
after sourcing ROS and the workspace, with a fresh output path and the
original board bag, run the following.

```bash
export ROS_DOMAIN_ID=91 OPENBLAS_NUM_THREADS=1
python3 tools/benchmarking/heading_audit.py "$BAG" "$OUT" --warmup-ms 250 \
  --slam-yaml config/indoor15.yaml --rig-yaml config/uno_phone_rig.yaml --trace-map
python3 tools/diagnostics/hold_report.py "$BAG" config/uno_phone_rig.yaml "$OUT" --seconds 15
```
