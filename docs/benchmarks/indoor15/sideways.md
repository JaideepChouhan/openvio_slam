# Indoor15 · When tilt drift changes the scale of a sideways move

January 1, 2027 · [Previous geometry test](geometry.md) · [Baseline f305230](https://github.com/JaideepChouhan/openvio_slam/tree/f305230) · [15 FPS targets](profile.md)

**The same 1,771 checkerboard points now have 8.50% depth error at the
90th percentile, down from 13.18%.** The largest change came from the
December 29 continuous recording. Its p90 fell from 29.45% to 9.22%.
Position improved slightly. Orientation and the underlying filter stayed
unchanged.

![Lateral discrepancy during sideways movement and p90 depth error before and after correction](sideways.png)

## What went wrong

When the robot moves sideways, a nearby feature travels farther across the
image than a distant one. Flow alone gives translation divided by depth.
Our velocity observer uses the IMU to put that movement into metres. If
it overestimates the translation, even accurately tracked pixels place
points too far away.

The observer rotates specific force into fixed axes using its own gyro
integration. Its three-block difference cancels a **constant** acceleration
error. If tilt drifts, the projection of gravity into the sideways axis
changes. That extra signal survives differencing. The old scale estimate
used the ratio of the two signal magnitudes. The extra IMU energy could
therefore increase depth even as the robot reversed direction.

### Independent check on the December 29 continuous recording

We used the stationary 8 × 6 inner-corner checkerboard (23 mm pitch) as
an offline reference. For each three-block change we divided the board's
optical-axis distance at the last image by the observer's relative depth
to obtain a reference scale. This approximates the scene by one dominant
plane. The IMU change includes the calibrated camera lever arm.

Between 150 and 170 seconds after the first pose, we compared two estimates.

1. Fit a small rotation rate to the gyro camera orientation relative to
   the board camera pose. Take its cross product with the initial upward
   specific force. This predicts how quickly apparent acceleration changes.
2. Fit the same trend directly to the residual between the IMU change
   and the flow change multiplied by the reference scale. Include all
   28 matched three-block changes, even those rejected for scale.

| In axes of the first camera in the interval | Lateral | Vertical | Optical axis |
|---|---:|---:|---:|
| Predicted by relative tilt drift, mm/s³ | 38.3 | −3.5 | 16.6 |
| Fitted from the disagreement, mm/s³ | 39.7 | −0.4 | 7.6 |

Subtracting the predicted trend reduced the RMS vector residual from
**25.9 to 14.9 mm/s**. Fitting it directly gave 14.0 mm/s. During the
preceding 126–146 s hold the uncorrected RMS was only 2.3 mm/s.
This accounts for much of the lateral error. The optical-axis mismatch
remains. The experiment shares images, gyro integration and calibration
between estimates. It cannot uniquely identify sensor bias, mount motion
or time alignment as the source of the tilt drift.

## What changed in the observer

For three consecutive blocks of duration a, b and c, let x be the
second difference of mean flow velocities, and y the equivalent IMU
change. Both use the actual midpoint spacing ratio (b+c)/(a+b).
Integrating an acceleration error of the form A + jt and averaging
velocity over each block gives the model below. D is a shared scale
in metres and j is a three-component acceleration slope.

```text
y = D x + k j + residual
k = (b + c)(a + b + c) / 6
```

For equal durations T, k is T². Each change contributes one row to X
and Y. Project the time column k out of both arrays before solving for
D. The inner product below sums over all rows and all three axes.

```text
X' = X − k (kᵀ X) / (kᵀ k)       Y' = Y − k (kᵀ Y) / (kᵀ k)
D  = <X',Y'> / <X',X'>           j  = kᵀ (Y − D X) / (kᵀ k)
```

In a cached trial on the difficult recording, keeping a magnitude ratio
after projection yielded 11.54% p90. Fitting the slope instead reduced it
to 9.22%. The slope can underestimate depth when flow is noisy. We use it
only under the following empirical conditions.

- The original fit passes its motion, direction, age, depth and conflict
  checks. We keep the raw scale for testing incoming changes.
- At least five admitted changes contribute, with ≥15 mm/s RMS residual.
  The existing history holds at most 16 changes over 15 seconds.
- Projection preserves at least half the flow energy. Projected correlation
  is ≥0.93, residual energy falls by at least half and current depth stays
  inside the observer's 0.1–10 m sanity limits. Map limits still apply.

Otherwise the existing result stands. The correction uses past measurements
only. It does not adjust the gyro bias, alter the Kalman update or require
a board at runtime. The [Indoor15 profile](../../../config/indoor15.yaml)
enables it. Other profiles default to off. See the
[observer](../../../openvio_slam/estimator/visual_velocity.py) and
[analytic tests](../../../tests/unit/test_scale_ramp.py).

## Replay results

The four short recordings started cold. Both continuous recordings used
their recorded output timestamps. All runs used the same calibrated rig,
15 FPS profile, map revision policy and 250 ms warmup setting as the
baseline. The same tracks and reference images matched in each pair.
The table shows **median / p90 absolute relative optical depth error in
percent** after the last available map revision.

| Recording | Scored points | Before | With correction | Corrected velocity estimates / emitted |
|---|---:|---:|---:|---:|
| Dec 28 sideways | 412 | 2.06 / 3.34 | 2.06 / 3.34 | 0 / 63 |
| Dec 28 forward | 164 | 1.51 / 3.39 | 1.51 / 3.39 | 0 / 59 |
| Dec 29 sideways | 331 | 4.93 / 8.52 | 4.93 / 8.52 | 4 / 70 |
| Dec 29 forward | 52 | 8.07 / 11.04 | 8.07 / 11.04 | 0 / 64 |
| Dec 29 continuous | 501 | 3.29 / 29.45 | 3.29 / 9.22 | 34 / 144 |
| Dec 30 continuous | 311 | 1.44 / 8.49 | 1.18 / 7.90 | 39 / 132 |
| **Pooled** | **1,771** | **2.53 / 13.18** | **2.43 / 8.50** | **77 / 532** |

Of the 1,771 points, 362 improved, 101 worsened and 1,308 were unchanged
within 0.000001 percentage point. For the 213 points admitted from 150.4
to 170.3 s on December 29, the median overestimate fell from 23.89% to
8.42%. At **first admission** the pooled median / p90 fell from
4.78 / 22.33% to 4.67 / 13.61%. The short December 29 sideways and forward
clips still exceed 20% p90 at admission. Later revisions matter.

| Recording | Camera position RMS before → after, cm | Final error, cm | Attitude RMS, degrees |
|---|---:|---:|---:|
| Dec 28 sideways | 1.563 → 1.563 | 1.605 | 1.348 |
| Dec 28 forward | 1.820 → 1.820 | 1.206 | 1.704 |
| Dec 29 sideways | 2.407 → 2.407 | 1.131 | 3.314 |
| Dec 29 forward | 3.588 → 3.588 | 4.138 | 2.698 |
| Dec 29 continuous | 1.572 → 1.531 | 0.544 | 1.422 |
| Dec 30 continuous | 1.675 → 1.666 | 1.088 | 1.176 |

For a second check, we differenced board-derived IMU positions between
the exact endpoints of each velocity block and expressed the mean velocity
in the ending IMU axes. RMS vector error fell from 1.19 to 0.99 cm/s on
December 29 (144 matched continuous blocks) and from 1.43 to 1.39 cm/s
on December 30 (129). On the short December 29 sideways clip the four
changed estimates slightly worsened from 0.124 to 0.125 cm/s RMS.

## What stayed the same

The raw filter states, covariance, feature decisions, output orientations,
metric-active flags and pose timestamps matched exactly. The correction
does not restore missing visual updates. On the [measured room route](room-stops.md)
it never activated. The 56 points, 2.21 cm stop RMS and 1.06 cm final
error stayed unchanged. The ruler checks positions only.

The six board recordings now meet the proposed numerical depth thresholds
after revision. They were used for development. They do **not** establish
a working distance range. That requires repeated tests at fixed distances
and unseen room geometry. The December 29 short clips still miss the 2°
attitude target, and the forward clip exceeds both 3 cm position limits.

## Laptop cost

| Recording | CPU ms/output before → after | Frame service p95 ms before → after | Frames over 66.7 ms after / timed |
|---|---:|---:|---:|
| Dec 28 sideways | 12.47 → 12.12 | 23.11 → 21.00 | 0 / 1,518 |
| Dec 28 forward | 12.54 → 12.75 | 21.78 → 22.94 | 0 / 1,039 |
| Dec 29 sideways | 12.31 → 12.36 | 24.26 → 22.76 | 0 / 1,038 |
| Dec 29 forward | 11.99 → 11.92 | 22.93 → 23.00 | 1 / 1,038 |
| Dec 29 continuous | 12.37 → 11.99 | 24.05 → 21.63 | 1 / 4,510 |
| Dec 30 continuous | 12.16 → 11.97 | 23.50 → 21.13 | 0 / 4,709 |
| Room stops | 12.14 → 12.46 | 20.88 → 22.28 | 0 / 3,291 |

Each run used one OpenCV worker, one BLAS worker and map tracing.
Cooling pauses between groups of images were outside the service timer.
The baseline timings came from the earlier geometry experiments. Differences
between runs include CPU frequency and thermal variation. We draw no speedup
conclusion. These offline figures exclude phone transport, live queues and
the dashboard. Raspberry Pi performance still requires a hardware test.

An isolated check replayed 558 cached block evaluations from December 29
continuous, alternating the flag over 20 pairs of ten repetitions. Median
thread CPU for the block fits rose from 8.44 to 10.79 ms **per recording**,
roughly 0.5 µs extra per image. This isolates the calculation and excludes
tracking and IMU integration. Each active history row adds two 3-vectors
and one scalar, at most 112 double values plus Python object overhead.
There are no new stored images or filter states.

## Reproduce

Follow the [benchmark setup](../README.md) to set BAG, create a fresh OUT,
source ROS and extract corners.npz. The recordings remain private. Use the
same input, calibration and startup for both runs. For continuous recordings
set the live mask as in the [triangulation replay](triangulation.md#reproduction).

```bash
mask=()
# For continuous recordings uncomment the following after setting LIVE.
# mask=(--match-odom --live-mask "$LIVE")
sed 's/visual_velocity_scale_ramp: true/visual_velocity_scale_ramp: false/' \
  config/indoor15.yaml > "$OUT/off.yaml"
cp config/indoor15.yaml "$OUT/on.yaml"
for mode in off on; do
  python3 tools/benchmarking/scale_audit.py "$BAG" "$OUT/$mode.npz" \
    --audit-csv "$OUT/$mode.csv" --warmup-ms 250 --trace-map --cv 1 \
    --slam-yaml "$OUT/$mode.yaml" --rig-yaml config/uno_phone_rig.yaml "${mask[@]}"
  python3 tools/benchmarking/indoor_report.py "$OUT/$mode.npz" \
    --cache "$OUT/corners.npz" --bag "$BAG"
done
python3 tools/benchmarking/metric_drift.py "$OUT/corners.npz" config/uno_phone_rig.yaml \
  "$OUT/off.npz" "$OUT/on.npz" --bag "$BAG"
```

For the December 29 continuous interval, reproduce the independent tilt
comparison with the following command. Use seconds relative to the first
audit row in the selected segment. The report uses the rig's camera time
offset to match **exact** image stamps. It does not interpolate missing poses.

```bash
python3 tools/benchmarking/indoor_report.py "$OUT/on.npz" \
  --cache "$OUT/corners.npz" --bag "$BAG" --rig-yaml config/uno_phone_rig.yaml \
  --audit-csv "$OUT/on.csv" --segment 1 --interval 150 170
```

Use [profile_mapping.py](../../../tools/benchmarking/profile_mapping.py)
in place of scale_audit.py and omit the CSV option for timing. CSV writing
adds work. The offline [residual check](../../../tools/benchmarking/scale_residual.py)
is designed for short, nearly frontal board intervals with small relative
orientation drift. For the next validation, repeat the sideways movement
in a new scene with independently measured depths and score first estimates
separately from revised points.
