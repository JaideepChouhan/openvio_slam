# Why metric tracking dropped during a turn

December 30, 2026 · [Live recording](../../benchmarks/indoor15/dec-30.md) · [Metric output design](../08-scale/motion.md) · [Indoor15 targets](../../benchmarks/indoor15/profile.md)

## Trace the failure before tuning the filter

The December 30 recording starts before camera initialization. Replay the
entire history with the 4,709 recorded pose timestamps. Starting a fresh
filter at the turn would discard the very scale estimate under test.

At [9cf7898](https://github.com/JaideepChouhan/openvio_slam/tree/9cf7898)
every one of the 99 intervals ending between 118.605 and 125.220 seconds
after the first published pose had a valid optical flow step. All 99 used
raw filter displacement. The scale observer had four accepted changes with
aggregate coherence near 0.83, and the most recent was less than 2.2 s
old when the output switched. The 15 s expiry, camera queue and depth
ceiling did not cause the switch.

The observer compares two changes computed from three consecutive blocks.
The vector x comes from rotation-compensated flow in units of reference
depth per second. The vector y comes from specific force and the rotating
camera offset in m/s. Unequal midpoint spacing is accounted for. If
the scene model fits, y should be close to s times x for a positive scale s.

| Seconds | ‖x‖ (1/s) | ‖y‖ (m/s) | Direction cosine | Original decision |
|---:|---:|---:|---:|---|
| 116.490 | 0.03077 | 0.04913 | 0.9807 | Fourth accepted change |
| 117.969 | 0.04223 | 0.01650 | −0.3372 | First conflict |
| 118.687 | 0.04772 | 0.02827 | 0.7498 | Second conflict disables scale |
| 119.409–124.541 | | | | Eight blocks with insufficient excitation |
| 125.304 | 0.06584 | 0.02105 | 0.9999 | New support clears the conflict count |

The original gate required ‖x‖ > 0.03 and ‖y‖ > 0.015. Among excited
changes, every cosine at or below 0.75 counted as a contradiction.
That made an almost qualifying, correctly sized change as damaging
as motion in an opposing direction. The subsequent quiet blocks could
neither confirm nor contradict the existing fit. Two conflicts persisted
for 6.6 s even though image tracking continued.

During fallback the output copied the filter's position increments.
The IMU-origin displacement along world Y was −8.49 cm. The board gave
+1.17 cm after accounting for the lens offset. Removing visual position
corrections alone from those increments left −6.72 cm. This rules out a
single visual correction as an explanation for the whole discrepancy.
The [audit](../../../tools/benchmarking/scale_audit.py) splits the raw Y
increment into −5.56 cm of inertial propagation, −1.16 cm of zero-velocity
corrections and −1.77 cm of visual corrections. These are increments along
one trajectory. Earlier corrections affect later propagation, so these
numbers do not predict the result of disabling a filter update. The
physical source of the sensor disagreement remains uncertain.

## Reproduce the audit

Use the [setup guide](../../getting-started/README.md). Set `BAG` to a
local continuous bag containing the live odometry from startup. A clean
checkout of the commit introducing this report runs the original estimator.
The [audit](../../../tools/benchmarking/scale_audit.py) instruments offline
replay only. Use the normal benchmark entry point for timing.

```bash
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
OUT=$(mktemp -d)
RIG=config/uno_phone_rig.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$RIG" "$OUT/live.npz"
python3 tools/benchmarking/scale_audit.py "$BAG" "$OUT/replay.npz" \
  --audit-csv "$OUT/scale.csv" --slam-yaml config/indoor15.yaml \
  --rig-yaml "$RIG" --warmup-ms 250 --trace-map \
  --live-mask "$OUT/live.npz" --match-odom
```

Each CSV row ends at the indicated frame. Time restarts with each new
output observer. Blank cosines mean there is no three-block direction
test on that frame. Compare `step`, `conflicts`, `fit_age_s`, `sample` and
`active` separately. Sum the raw world-axis increments from propagation,
zero-velocity updates and visual corrections. Compare that sum with
`raw` and then with the published `output` increments. The Indoor15
profile disables planar corrections. Other profiles can have additional
sources of state changes. Keep recordings and traces local.

## Preserve compatible evidence without learning from it

The [updated observer](../../../openvio_slam/estimator/visual_velocity.py)
separates two questions. Does this change qualify for fitting a **new**
scale? If it fails, is it strong enough to contradict the **previous**
scale?

The first test stays unchanged. Only sufficiently excited changes with
a cosine above 0.75 enter the fit and clear its conflict counter. For
a failed directional test, compare the observed residual to both signal
magnitudes at the last validated reference depth s.

```text
‖s x − y‖² < min(s² x·x, y·y)
           ⇔ 2 s x·y > max(s² x·x, y·y)
```

This is a conservative geometric heuristic. At equal magnitudes a
directional difference of 60° or greater fails. Mismatched magnitudes
demand closer directional agreement. The observer already computes all
three dot products. At 118.687 s the old scale was 0.689 m. The
predicted and measured change magnitudes were 0.0329 and 0.0283 m/s.
Their residual was 0.0221 m/s, smaller than either signal.

A compatible but ambiguous change leaves the old fit and conflict
count untouched. It cannot initialize scale, vote for a new value, erase
a conflict or refresh a timestamp. The existing fit can still provide a
velocity using current flow. Every completed block must still pass the
original depth and coherence checks. Missing flow revokes the extra
compatibility check. Old or insufficient evidence cannot use it. Two
contradictions still disable output and a third clears the fit.

## Controlled trials

For quick comparisons we recorded the inputs to the observer and output
layer during one unchanged replay. The cached baseline reproduced the
published positions. The final comparison below reruns the full estimator
from the raw recording. No board measurement enters the estimator.

| December 30 trial | Metric intervals out of 99 | Position RMS | Final error |
|---|---:|---:|---:|
| Original | 0 | 7.43 cm | 7.31 cm |
| Subtract visual position corrections from fallback | 0 | 5.90 cm | 5.38 cm |
| Integrate endpoint velocity during fallback | 0 | 5.07 cm | 4.12 cm |
| Lower admission cosine to 0.70 | 99 | 4.43 cm | 6.75 cm |
| Require three conflicts to disable output | 99 | 4.45 cm | 6.76 cm |
| **Retain compatible scale** | **99** | **4.45 cm** | **6.76 cm** |

The two fallback trials changed displacement while leaving the tracking
loss in place. Lowering admission let weaker evidence enter the fit and
changed both December 29 short board trajectories. Waiting for a third
conflict also delays rejection of clearly opposing motion. We retained
the original acceptance threshold and the two-conflict protection.
Endpoint error alone would have favored integrating velocity despite
the incorrect motion direction during this turn.

## Full replay of the affected recording

![Location of the recovered intervals and remaining gap](turn-error.png)

Each curve uses the same timestamp intersection with the board. The
labels at the right show the norm of the mean error vector over seconds
145–146, after both turns. The shaded area marks the original dropout.

| Measurement | Original | Fixed |
|---|---:|---:|
| Metric intervals in seconds 110–140 | 209 / 449 | 308 / 449 |
| IMU displacement Y in the 99 intervals, board +1.17 cm | −8.49 cm | +1.39 cm |
| Camera position error after turns | 11.27 cm | 2.99 cm |
| After sideways cycles, seconds 200–201 | 9.57 cm | 5.19 cm |
| After forward cycles, seconds 260–261 | 7.34 cm | 6.74 cm |
| Position RMS across 4,681 board observations | 7.43 cm | 4.45 cm |
| Peak camera position error | 16.80 cm | 11.67 cm |
| Final position error | 7.31 cm | 6.76 cm |
| Attitude RMS | 4.37° | 4.37° |
| Pose-derived velocity RMSE across 52 moving windows | 3.45 cm/s | 3.37 cm/s |
| Replay map admissions | 1,308 | 1,310 |

**The specific dropout is fixed.** Metric tracking first starts at 115.764 s.
A separate 55-frame gap remains from 130.431 s until 134.078 s. Older
observations expired and the remaining fit's coherence fell to 0.774,
below 0.80. At two remaining observations the stricter 0.93 threshold
applies. Preserving a scale after its own supporting evidence expires
would bypass a different check. The largest body step remains 5.16 cm.
The next experiment should examine how to regain scale after expiry and
how to prevent jumps when falling back, using independent measured turns.

A separate trial switched back to 0.30 s startup blocks after every
unsuccessful block. It still resumed tracking at 134.078 s. December 30
position RMS rose from 4.45 to 4.95 cm and December 29 from 2.85 to
5.69 cm. We kept the 0.70 s steady-state duration.

## Regression checks across eight recordings

The previous continuous recording and all four short board recordings
produced identical saved arrays before and after the fix. So did the room
repeat. The table reports camera error with the 23 mm board, a single
initial rigid alignment and no fitted scale. Numbers are rounded from the
full traces. Each row has its own set of shared timestamps.

| Recording | Board poses | Position RMS, cm | Final error, cm | Attitude RMS |
|---|---:|---:|---:|---:|
| Dec 30 continuous | 4,681 | 7.43 → 4.45 | 7.31 → 6.76 | 4.37° |
| Dec 29 continuous | 4,503 | 2.85 | 2.99 | 7.31° |
| Dec 29 sideways | 1,031 | 2.71 | 3.10 | 3.62° |
| Dec 29 forward | 1,037 | 3.59 | 4.15 | 2.72° |
| Dec 28 sideways | 1,517 | 4.92 | 6.89 | 4.15° |
| Dec 28 forward | 1,039 | 5.32 | 7.24 | 3.68° |

The first room replay increased metric coverage from 112 to 133 of
919 poses. It retained 100 map admissions. The repeat held at 153 of
981 poses and 269 admissions. Maximum body steps were still 13.83 cm
and 22.51 cm respectively. Neither room run has measured ground truth.
More flow coverage alone cannot establish better position accuracy.

Across all eight replays the raw filter histories, final covariance,
feature decisions, active-track counts, pose timestamps and published
quaternions were identical. No formerly active interval lost coverage.
The change affects the observer, published translation and derived map
geometry. The December 30 run informed this change. A fresh live test
is still needed, including the [initial reference check](../../benchmarks/indoor15/dec-30.md#reference-checks-and-limitations).

## Compute and reproduction

With the offline audit disabled, the December 30 replay took 49.18 s
of process CPU before and 48.21 s after over 323.12 s of input. That is
15.22% and 14.92% of one laptop core. Image processing p95 was 17.00
and 16.45 ms. The updated p95 across the eight runs ranged from 15.52
to 21.71 ms, within the 50 ms offline target. The laptop throttled during
these tests. These single runs show no clear increase in cost. They
cannot establish a speedup. Replay excludes bag loading, the live queue,
network, phone and dashboard. [Pi 5 measurement](../../benchmarks/raspberry-pi/budget.md)
is pending.

The fix stores one scalar and uses a few arithmetic operations on an
excited block that missed the strict direction test. It adds no image
storage, tracking pass, matrix factorization or extra IMU processing.
The 15 FPS, 80-feature and 12-clone ceilings are unchanged.

For a comparison, use separate clean checkouts of
[bd15f0f](https://github.com/JaideepChouhan/openvio_slam/tree/bd15f0f)
and the fixed version. In both, repeat the command above with
`tools/benchmark_vio.py` instead of `tools/benchmarking/scale_audit.py`,
omit `--audit-csv` and its path, and save to different NPZ files. For
the six short clips omit `--live-mask` and `--match-odom` because the
recordings begin after live initialization. These are fresh-start
comparisons. For a board recording use the same extraction for both
trajectories, with `BEFORE` and `AFTER` set to the NPZ paths.

```bash
python3 tools/calibrate_rig.py extract "$BAG" "$OUT/corners.npz" --square-mm 23
python3 tools/benchmarking/metric_drift.py "$OUT/corners.npz" "$RIG" \
  "$BEFORE" "$AFTER" --bag "$BAG" --motion
```
