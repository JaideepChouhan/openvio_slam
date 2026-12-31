# Indoor15 · Recovering metric position after a pause

December 31, 2026 · [Live room baseline](room-stops.md) · [Acceptance criteria](profile.md) · [Prior estimator](https://github.com/JaideepChouhan/openvio_slam/tree/9f53596)

**The estimated error on the third return fell from 44.23 to 1.06 cm.**
The six-stop 3D RMSE fell from 28.95 to 2.21 cm. We replayed the same 3,291
pose timestamps from the measured room recording with its original 15 FPS
setting and 99.61 Hz IMU. This is now development data. A fresh live route
is needed to confirm the result. The sparse map still contained zero points.

![Forward position and the two sources of metric motion during the measured room replay](recovery.png)

## What failed

The initial thumbnail matched the first few images, then lost all usable
matches as the view changed during startup. The median count across the
recording was zero. Only two of 667 checks gave consistent attitude matches.
The camera and IMU alone cannot tell us why the initial image changed.

A separate [visual velocity observer](../../../openvio_slam/estimator/visual_velocity.py)
found a metric scale from corresponding changes in optical flow and
integrated acceleration on the first outward move. Its 15 s history expired
during the pause. That left too little consistent excitation to estimate
scale again. The original fit was active on 219 poses between 93.33 and
108.82 seconds. No later fit passed.

In fallback, the filter applied zero-velocity updates with individual world-X
position corrections of **+31.80 and +37.75 cm**. A velocity measurement
can change position through the filter's position–velocity cross-covariance.
The corrections were estimate revisions, not physical motion. The output
predicted from velocity and limited pending corrections to 10 cm, permanently
losing 21.98 and 28.15 cm along world X. Simply retaining all corrections
still left [12.70 cm of final error](room-stops.md).

## What changed

1. **Refresh a lost startup image once.** In the first five seconds, before
   the first metric fit, four consecutive checks with fewer than 18
   bidirectional matches allow replacement of the initial thumbnail.
   In this replay replacement occurred at 4.28 s. Median surviving matches
   rose to 73. A later loss cannot keep moving the reference.
2. **Learn a local depth while scale is known.** The existing 320 × 240
   [view matcher](../../../openvio_slam/estimator/attitude_anchor.py)
   reuses its forward and backward optical flow tracks about every 0.3 s.
   Two consecutive supported metric views must agree on reference depth
   within 20% and stay inside 0.35–1.50 m. A continuation of a prior fit
   cannot teach a new reference depth.
3. **Recover only with current visual evidence.** With the original fit
   inactive, wait for the fallback position to move at least 1.5 cm from
   its last supported position. Require a fresh, spatially distributed match
   with at least 24 points and at least half the reference features.
   Consecutive matches must be within 0.5 s and differ by less than 8% of
   reference depth. Reject insufficient overlap, excessive residual,
   oblique views and travel beyond 35% of reference depth. A missing flow
   step or failed view check ends recovery. Two valid checks are needed to
   resume. Discard learned depth after 15 s without view support.
4. **Keep the sources separate.** [MetricMotion](../../../openvio_slam/estimator/metric_motion.py)
   scales the current flow increment and subtracts the rotating camera
   lever arm. It corrects the output toward the measured view in the same
   coordinate system. The 5 cm/s correction limit and 10 cm pending limit
   remain. Alignment never enters twist. The raw filter still receives its
   own zero-velocity updates. When visual support is missing, ordinary
   fallback still has the original clipping risk.

### Geometry and limits

Let p be a normalized reference pixel and b the current pixel rotated
back into the reference view and normalized again. For an effective
front-facing depth Z, camera displacement d in units of Z obeys
`p − b = d_xy − b d_z`. Centering b over all matches gives a scalar
least-squares fit for forward travel. We reject a median normalized residual
above 0.01 or fewer than 70% of residuals under 0.02. For a relative
camera rotation R, current depth divided by reference depth is
`(1 − d_z) / R[2,2]`. The scene can contain multiple depths, so this
is a local approximation. When a consistent homography also explains
the displacement within 8% of Z, we use its translation to reduce the
effect of pitch error. This does not replace the estimator's pitch.

The recovery mode supplies **derived output**. It cannot independently
bootstrap scale, produce a new visual velocity observation for the filter,
or validate depth for mapping. The calibrated view must still be visible.
There is no new detector, image pyramid, clone or map allocation.
The 80-track and 12-clone ceilings remain.

## Accuracy checks

| Measured stop | Original 3D error | Updated 3D error | Updated forward position |
|---|---:|---:|---:|
| B1, 10 cm | 2.52 cm | 2.51 cm | 10.97 cm |
| A1, start | 7.08 cm | 2.16 cm | 0.66 cm |
| B2, 10 cm | 10.98 cm | 2.85 cm | 11.62 cm |
| A2, start | 27.17 cm | 0.94 cm | −0.68 cm |
| B3, 10 cm | 46.46 cm | 2.88 cm | 10.80 cm |
| A3, start | 44.23 cm | 1.06 cm | 0.23 cm |

The six-leg mean absolute distance error fell from 5.62 to 1.61 cm.
The [scorer](../../../tools/benchmarking/route_holds.py) uses the original
manual stop times and camera lever arm, with no scale fit or per-leg
realignment. These are stop errors only. The room has no independent
continuous trajectory or orientation reference. The refreshed thumbnail
changes estimated orientation on this recording.

| Experiment on the room recording | Stop RMSE | Final error |
|---|---:|---:|
| Original live output | 28.95 cm | 44.23 cm |
| Refresh thumbnail alone, cached inputs | 28.29 cm | 43.25 cm |
| Reuse reference scale with flow alone, cached inputs | 3.12 cm | 3.58 cm |
| Also use corroborated homography, cached inputs | 2.37 cm | 1.06 cm |
| Also require motion after scale loss, full replay | **2.21 cm** | **1.06 cm** |

The movement requirement mattered. Immediate switching changed the
December 29 sideways final error from 1.13 to 2.96 cm. Waiting preserved
the original result. On the room run the final version used the original
metric fit for 219 poses, recovered view scale for 1,532 and ordinary
fallback for 1,540, including startup rest. The largest pending correction
was 3.64 cm. The largest single position step was 1.83 cm.

### Regression checks

We replayed cached filter states, observer steps, fit decisions and actual
thumbnail images through the output model. The six [checkerboard recording
scores](../../experiments/08-scale/position.md) stayed unchanged at the shown
precision. Recovery did not engage on these six recordings.

| Recording | Camera RMS (cm) | End (cm) | Orientation RMS |
|---|---:|---:|---:|
| Dec 30 continuous | 1.68 | 1.09 | 1.18° |
| Dec 29 continuous | 1.57 | 0.54 | 1.42° |
| Dec 29 sideways | 2.41 | 1.13 | 3.31° |
| Dec 29 forward | 3.59 | 4.14 | 2.70° |
| Dec 28 sideways | 1.56 | 1.61 | 1.35° |
| Dec 28 forward | 1.82 | 1.21 | 1.70° |

The December 29 forward clip still misses both 3 cm targets. On two earlier
room clips recovery engaged for 361 and 39 poses. Both still reached the
10 cm pending bound. Those recordings lack measured marks, so neither can
establish a position improvement.

## Why there was no visual Kalman update

**Zero tracks reached the statistical outlier test.** Of 21,430 tracks with
at least three observations in the filter window, 21,381 lacked 2° of
rotation-compensated parallax. The other 49 gave finite triangulations.
31 had nonpositive depth in at least one view. The remaining 18 were
closer than 10 cm in at least one view. None were usable. Increasing
the chi-squared threshold would have no effect.

We repeated triangulation on the same observations and camera clones
while passing only the original results to the estimator. Counts below
are survivors at each successive check. The 10 cm filter depth check is
distinct from the display mapper's 35 cm minimum.

| Minimum parallax | Angle | Finite | Positive in all views | ≥10 cm in all views | Reprojection |
|---|---:|---:|---:|---:|---:|
| 2° deployed | 49 | 49 | 18 | 0 | 0 |
| 1° diagnostic | 282 | 282 | 184 | 16 | 12 |
| 0.5° diagnostic | 1,189 | 1,189 | 749 | 441 | 433 |

The diagnostic survivors have **not** passed statistical gating or
demonstrated correct depth. A lower threshold increases triangulation
work and sensitivity to angular error. We kept the 2° limit. The
display mapper retained zero of 2,184 candidates. The raw filter states,
final covariance, feature decisions, fit flags, visual velocity samples,
track counts and pose timestamps matched the original replay exactly.

A forward route creates little angular separation near the optical axis,
especially within the 12-clone window. The depth failures also warrant
checking clone translations against observed motion. The counts alone
cannot distinguish pose error, correspondence error and weak geometry.
The next independent test should include measured lateral motion in a
new room view with a nearby object and a farther background. Check both
endpoint accuracy and the first stage where tracks disappear.

## Laptop computation

On the i7-8650U with one OpenCV and BLAS thread, the recovery replay
before the final code cleanup took **32.91 ms p95** and 45.99 ms p99
from IMU advancement through pose publication. One of 3,291 poses
exceeded 66.7 ms (69.29 ms elapsed, 17.33 ms worker CPU). The original
room benchmark measured 21.69 ms p95. Laptop temperatures and load
differed. The throttle counter increased during the new replay, so this
comparison cannot isolate the cost of recovery. A second pass confirmed
the output with additional triangulation trials. Its timing includes
extra work and is excluded from the budget comparison.

For a closer comparison we alternated the two versions of the output
model on the same cached inputs and thumbnails, including both
directions of the optical flow match and excluding image downsampling. Across
19,041 paired calls on nine recordings, mean thread CPU was 0.903 ms
with recovery off and 0.953 ms with recovery on. The incremental
**0.050 ms per frame** would be about 0.08% of one laptop core at 15 FPS.
The room alone averaged 0.708 and 0.728 ms. These measurements cover
the output stage only. They do not predict live Raspberry Pi cost or
the cost of a populated map.

## Reproduce on a local recording

Use a sourced Jazzy workspace, an unused ROS domain, a continuous bag
including the original odometry, and [externally confirmed stop times](room-stops.md#repeat-the-test).
The raw recordings and images stay private. Use a fresh directory for
each run. This example runs at full replay speed. For the reported trials
we paused between batches of 15 images outside the per-frame timers.

```bash
export ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
out=$(mktemp -d)
rig=config/uno_phone_rig.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$rig" "$out/live.npz"
sed 's/view_recovery: true/view_recovery: false/' config/indoor15.yaml > "$out/off.yaml"
cp config/indoor15.yaml "$out/on.yaml"
for mode in off on
do
    python3 tools/benchmarking/profile_mapping.py "$BAG" "$out/$mode.npz" \
        --cv 1 --warmup-ms 250 --trace-map --rig-yaml "$rig" \
        --slam-yaml "$out/$mode.yaml" --live-mask "$out/live.npz" --match-odom
    python3 tools/benchmarking/route_holds.py "$out/$mode.npz" "$rig" marks.txt --distance-cm 10
done
```

For a separate diagnostic replay, add `--parallax-audit` to
[profile_mapping.py](../../../tools/benchmarking/profile_mapping.py).
Its JSON reports `tracks`, `parallax_trials` and `support`.
For per-frame data, run [scale_audit.py](../../../tools/benchmarking/scale_audit.py)
with the same replay arguments and `--audit-csv` followed by a fresh CSV
path. The `recovered` field is separate from the observer's `active` flag.
Use the earlier fallback-only audit only on the off trace. The regular
launch profile is unchanged.
