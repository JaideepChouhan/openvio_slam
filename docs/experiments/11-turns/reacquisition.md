# Scale continuity and fallback jumps at 15 FPS

December 30, 2026 · [Previous scale experiment](scale.md) · [Indoor15 targets](../../benchmarks/indoor15/profile.md)

The [baseline](https://github.com/JaideepChouhan/openvio_slam/tree/49f5c34)
already recovered 99 metric frames during turns. This experiment starts
with the **next 55 intervals**, from 130.354 to 134.036 seconds after
the first pose in the same recording. All camera and IMU limits stay fixed.
The board provides a scoring reference only.

## 1. What caused the second dropout?

At 130.431 s a fresh change agreed with the current reference depth
of 0.607 m. Its direction cosine was 0.862. At the same time two old
changes aged out of the 15 s window. The four remaining individual
scale estimates were 0.525, 1.597, 0.320 and 0.554 m. The unusually
large second estimate dominated the squared inertial terms. The pooled
coherence dropped to 0.774, below 0.80. As more rows expired, coherence
reached 0.928 with two rows left, just below the two-row requirement
of 0.93. A new pooled fit first qualified at 134.078 s.

The published position then depended on raw filter increments. At
131.510 s, over 77 ms, propagation contributed −0.024 cm along Y,
a zero-velocity update shifted Y by **+5.072 cm**, and visual correction
contributed zero. The raw three-dimensional position moved 5.16 cm.
The Kalman update can change position through velocity–position
cross-covariance. Copying that correction as one frame of robot motion
created the discontinuity.

## 2. Keep corroborated scale until a fresh fit returns

[MetricMotion](../../../openvio_slam/estimator/metric_motion.py) can now
continue an **already active** scale while the observer rebuilds support.
The [observer](../../../openvio_slam/estimator/visual_velocity.py) still
requires the original coherence and excitation tests to publish a new fit.

- Continuation starts only on a newly admitted change. Both that row and
  another unexpired row must support the prior scale using the
  [residual test](scale.md#preserve-compatible-evidence-without-learning-from-it).
- The deadline is the earlier of the original fit's freshness deadline
  and expiry of the second supporting row. Further compatible evidence
  cannot extend the original deadline.
- Missing flow, two conflicts, lost support, an out-of-range depth or
  expiry ends continuation. A new strict sample restores normal operation.
  An inactive output cannot bootstrap from this rule.
- The output still uses each current optical-flow step. No synthetic
  fit, independent velocity measurement or Kalman correction is created.

This closes the gap by preserving supported motion during reacquisition.
The time of the next strict estimate stays at 134.078 s.

| December 30 continuous recording | Baseline | Scale change alone |
|---|---:|---:|
| Metric intervals in the gap | 0 / 55 | 55 / 55 |
| Metric intervals in seconds 110–140 | 308 / 449 | 363 / 449 |
| Y displacement in gap, board −3.41 cm | −0.04 cm | −2.70 cm |
| Step at 131.510 s | 5.16 cm | 0.11 cm |
| Camera position error after turns | 2.99 cm | 1.50 cm |
| Camera position RMS | 4.45 cm | 3.96 cm |
| Final error | 6.76 cm | 6.39 cm |
| Largest remaining fallback step | 5.16 cm | 3.53 cm |

These are full matched-stamp replays using the [previous procedure](scale.md#compute-and-reproduction).
The baseline reproduced all 15 saved arrays. The scale change alone
does not address jumps during initialization, weak parallax or actual
loss of support. In the two room recordings the original maximum steps
were 13.83 cm and 22.51 cm.

## 3. Separate fallback motion from filter corrections

The raw filter has useful information even when a correction arrives
late. Throwing away the unapplied part at each handoff gives the next
motion estimate a different origin. We tested this using saved inputs
to the output layer before repeating the chosen approach on the bags.

| Trial on Dec 29 sideways | Position RMS | Final error |
|---|---:|---:|
| Original | 2.71 cm | 3.10 cm |
| Limit corrections and discard the remainder | 6.29 cm | 7.33 cm |
| Keep the remainder during fallback only | 4.80 cm | 5.59 cm |
| Carry a bounded correction across handoffs | 2.76 cm | 3.10 cm |

The two intermediate trials use the cached output observer frames, which
exclude the initialization-only frame. The original and retained methods
use the complete replay. The coverage change and correction policy are
independent. The Dec 29 sideways clip never entered scale continuation.

[MetricMotion](../../../openvio_slam/estimator/metric_motion.py) now
keeps a reference position separate from published odometry.

1. Advance the reference by the raw filter increment during fallback.
   When scale is available, use the previous metric displacement and
   alignment calculation in this reference frame.
2. Predict the next output with the lever-arm-corrected flow increment
   or the filter velocity times the actual interval in fallback. Skip
   velocity extrapolation across gaps longer than 300 ms.
3. Apply the vector difference between the prediction and reference,
   limited to **5 cm/s × elapsed time**. Cap the time budget at 300 ms.
   This uses the existing alignment speed limit. A real velocity above
   5 cm/s can still move the estimate faster.
4. Carry up to **10 cm** of remaining alignment error through a change
   of source. Discard excess so an outlier cannot schedule an arbitrary
   amount of future motion. Opposite corrections can cancel. With no
   further errors the maximum backlog takes two seconds to clear.
5. Keep alignment out of twist and center the fallback camera window
   on the published position, including before the first fit.

This policy trades some response time for continuity. A correction can
still move the reported position after the chassis stops. The raw
filter retains its own trajectory and uncertainty. The published output
is a derived estimate. A smooth path alone cannot establish accuracy.

## 4. Compare the finished pipeline with the same recordings

The two continuous replays use the recorded pose timestamps. The other
six clips start with fresh state. Peak step is the largest Euclidean
distance between successive published body positions across the entire
trace. It includes real movement. Position RMS and endpoint error refer
to the camera, compared against the same checkerboard poses after one
initial rigid alignment without a fitted scale. All distances are in cm.

| Recording | Peak step before → after | Position RMS before → after | Endpoint before → after |
|---|---:|---:|---:|
| Dec 30 continuous | 5.16 → 1.55 | 4.45 → 3.97 | 6.76 → 6.39 |
| Dec 29 continuous | 3.48 → 1.31 | 2.85 → 2.86 | 2.99 → 2.99 |
| Dec 29 sideways | 5.50 → 1.57 | 2.71 → 2.76 | 3.10 → 3.10 |
| Dec 29 forward | 1.61 → 1.61 | 3.59 → 3.59 | 4.15 → 4.15 |
| Dec 28 sideways | 2.08 → 1.00 | 4.92 → 4.92 | 6.89 → 6.89 |
| Dec 28 forward | 1.64 → 1.64 | 5.32 → 5.32 | 7.24 → 7.24 |
| Dec 29 room | 13.83 → 1.42 | Unmeasured | Unmeasured |
| Dec 29 room repeat | 22.51 → 1.81 | Unmeasured | Unmeasured |

![World Y motion during the turn and the room step before and after correction](reacquisition.png)

**Trade-offs.** The largest step in the December 30 fallback intervals
fell from 5.16 to 0.73 cm. The largest remaining step, 1.55 cm, was
during active flow. Over 52 moving board windows, velocity RMSE inferred
from position rose from 3.37 to 3.53 cm/s. On December 29 continuous
motion it rose from 2.51 to 2.74 cm/s. Spreading alignment corrections
can change the motion inferred from adjacent poses. Check reported
twist separately. December 30 attitude RMS remains 4.37°. Both the
3 cm position and 2° attitude targets still require work.

Both room runs hit the 10 cm pending limit and discarded excess
correction. The largest pending correction in any board run was 5.08 cm.
All eight runs ended with no correction pending, which does not guarantee
zero drift.

The two room runs have no measured ground truth. Smaller steps establish
continuity only. The first and repeat room replays admitted 100 and 269
sparse points respectively. December 30 continuous replay admitted
1,337 versus 1,310 before. These counts cannot establish depth accuracy.
All eight runs reproduced the baseline image timestamps, raw MSCKF
states, final covariance, feature decisions, active track counts,
strict velocity samples and published orientations. Only December 30
gained metric intervals. No run lost one.

## 5. Raspberry Pi budget and reproduction

The runtime change adds a three-element position reference and two
deadlines. It checks at most 16 stored changes at a failed block,
with no new image passes, features, IMU queue or estimator state
dimensions. Keep 640 × 480, 15 FPS, 80 features and 12 clones.

On the cached observer inputs, thread CPU time inside
`MetricMotion.update` averaged 43–69 µs per pose across the eight runs,
versus 36–68 µs before. The updated p95 was at most 102 µs. This
isolates the output calculation and excludes feature tracking,
triangulation and publishing.

The laptop thermally throttled. We paused the offline worker briefly
when hot during the final replays. On December 30 data the process used
51.90 s of CPU before and 47.78 s after over 323.12 s of input. Image
handler wall-time p95 measured 20.35 and 17.33 ms respectively. These
are single, thermally confounded measurements. Do not infer a speedup
or live latency from them. The profiler excludes bag loading, live
scheduling, networking and the dashboard. Pi measurements remain open.

Repeat the [replay commands](scale.md#compute-and-reproduction) using
`49f5c34` as baseline, [7a0dc2c](https://github.com/JaideepChouhan/openvio_slam/commit/7a0dc2c)
for scale alone and the version containing this section for both changes.
The updated [offline CSV](../../../tools/benchmarking/scale_audit.py)
includes `continuing` for output using a corroborated prior and `pending_m`
for the remaining alignment distance. To check the step bound on a replay,
run the following with `AFTER` set to
the saved replay NPZ path.

```bash
python3 - "$AFTER" <<'PY'
import sys
import numpy as np

with np.load(sys.argv[1]) as data:
    x = data["states"]
    dt = np.diff(data["image_ns"]) * 1e-9
    assert np.all(dt > 0)
    step = np.diff(x[:, :3], axis=0)
    predicted = x[1:, 3:6] * dt[:, None]
    predicted[dt > .3] = 0.
    correction = step - predicted
    assert np.all(np.linalg.norm(correction, axis=1) <= .05 * np.minimum(dt, .3) + 1e-10)
    print("Peak step in cm", 100 * np.linalg.norm(step, axis=1).max())
PY
```

Before navigation, repeat on a fresh live route with a measured turn,
a period of weak texture, pauses and an independent endpoint. Measure
how far the pose moves after the robot stops.
