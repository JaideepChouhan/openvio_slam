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
