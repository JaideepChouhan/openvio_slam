# Heading drift and stationary odometry at 15 FPS

January 2, 2027 · [Previous run](mixed-depth.md) · [Profile](profile.md) · [Per-recording CSV](heading-and-stops.csv)

**Use local odometry for motion and the map pose for localization.**
The camera can recognize a previous view several seconds after the robot
stops. That improves the estimated location of a stationary robot. It
should not tell a controller that the chassis has travelled.

**Decision — keep the 15 FPS limit.** Across ten board recordings, the
registered filter heading improved from 3.14° to 1.11° RMS. Removing
registration gives 3.01°. The corrected map passes the same eight pose
tests as before. Local odometry passes six and has less apparent motion
during stops. Do not rely on it alone for returning to a measured location.

## What changed for ROS consumers

The following applies to the opt-in [Indoor15 configuration](../../../config/indoor15.yaml)
with the calibrated rig. The original configuration defaults remain off.

| Output | Meaning |
|---|---|
| `/odom`, TF `odom → base_link` | Continuous local motion. During a visually confirmed stop, hold the pose and report zero linear velocity. Local error can accumulate. |
| `/openvio/map_odom` | Corrected pose in `map`, published when subscribed. This can change during a physical stop. The twist describes the body, excluding alignment corrections. |
| TF `map → odom` | The difference between the two estimates at the same timestamp. Use one broadcaster for this transform. |
| `/openvio/path`, `/openvio/map_points` | Local path and cloud in `odom`. The cloud is transformed on publication so the existing dashboard uses matching coordinates. |

During a confirmed hold, solve `T_map_odom = T_map_body × inverse(T_odom_body)`
with the last local pose fixed. On release, retain the transform and solve
for the new local pose. Reset both frames on a VIO restart. The
[local odometry code](../../../openvio_slam/estimator/local_odometry.py)
stores one pose and one transform. It never feeds a held pose back as
a Kalman measurement.

## What caused the errors

We used the blue 39 cm recording and December 29 forward clip for
diagnosis. The previous filter had a 12-clone window, roughly 0.8 s at
15 FPS. The output had a much longer-lived visual reference. The filter
could accumulate yaw disagreement with the initial view while the
published orientation looked good. Gravity constrains tilt. Without a
reliable visual revisit or another heading reference, absolute heading
is unobservable.

On the blue run the signed world-vertical rotation error reached about
−5.7° after the movements. Instrumented velocity updates contributed
little yaw. The discrepancy built up during propagation and visual
batches. The data cannot distinguish physical gyro error from all camera,
timing and mounting effects. Changing the gyro rule from right endpoint
to midpoint reduced filter heading RMS from 3.06° to 2.49° here but
increased it from 2.57° to 3.78° on the forward clip. We rejected that
change.

At the end of the blue run the raw filter position was nearly fixed.
The output still followed delayed view alignment and scale corrections.
Between 65 and 75 seconds the diagonal of its position bounding box
was 5.94 cm. The new local pose varied by **0.13 cm** over the same
fixed interval. The map estimate continued to adjust by 5.94 cm.
This interval includes frames with insufficient evidence to hold the pose.

## How the filter uses the reference

The [motion estimator](../../../openvio_slam/estimator/metric_motion.py)
keeps the [existing bounded reference checks](mixed-depth.md). It subtracts
the previously applied heading alignment before asking for the next
total offset. Only the change about world gravity is applied to the active
filter. The pitch and roll estimates inside the filter remain gravity-based.

For a yaw rotation Q and current IMU center c, use

- `R' = Q R` for the IMU and each camera clone.
- `p' = c + Q (p − c)` for each clone. The IMU center stays at c.
- `v' = Q v`. Body velocity and biases are unchanged.
- `P' = J P Jᵀ` with Q on world position and velocity blocks and identity
  on right attitude errors and sensor biases. Rotate the affected XY rows
  and columns only.

This [coordinate change](../../../openvio_slam/estimator/state.py) preserves
relative clone geometry. The covariance is conditional on that alignment.
It does not include the uncertainty of the reference itself. Reusing pixels
as independent Kalman observations would risk counting information twice.
Report heading both with and without this registration. A smaller registered
error cannot establish a better gyroscope.

The [stop check](../../../openvio_slam/constraints/rest_bias.py) now checks
a fixed view every 0.5 s during the candidate hold. Local odometry requires
a confirmed stationary detector state, a verified view and valid flow.
A gyro residual over 0.007 rad/s releases the hold immediately. Excessive
flow, accumulated image shift and stale evidence also invalidate a hold.
The zero angular rate model still requires evidence of a bias shift.
A new bias prior requires two separate windows. Very slow motion can
remain ambiguous until the next fixed-view check.

![Heading before and after yaw registration and stationary changes in the local and map frames](heading-and-stops.png)

## What failed when the board was excluded

For the 39 cm clip, we excluded a fixed region covering **17.17%** of
the image. It contains the board throughout the recording plus a 16 px
margin. The offline test rejects ORB points, both endpoints of KLT tracks
and both endpoints of thumbnail reference matches in that region. The
board remains visible to the offline scorer. Image patches can extend
past the mask and supplemental display tracks can still see the board.
This is a feature exclusion test on the same scene.

| Map output with feature exclusion | Position RMS | Final error | Attitude RMS |
|---|---:|---:|---:|
| Previous profile | 7.11 cm | 9.92 cm | 2.73° |
| Heading registration alone | 7.11 cm | 9.92 cm | 2.73° |
| Force zero rate after a quiet view | 8.06 cm | 12.15 cm | 3.15° |
| Registration and forced zero rate | 8.06 cm | 12.14 cm | 3.15° |
| Final profile | 7.11 cm | 9.92 cm | 2.73° |

The first candidate treated a fixed view over three seconds as proof
of zero angular rate. On the unmasked blue run, position and attitude
RMS improved to 2.00 cm and 1.16°. Excluding the board reversed the result.
Removing the forced zero rate preserved the existing gyro model without
changing any threshold for a particular scene. Weak background geometry
remains a failure. No estimator code receives target distances, board
coordinates, trace names or motion schedules.

## Evaluation protocol

The baseline is [2ec57b3](https://github.com/JaideepChouhan/openvio_slam/commit/2ec57b35f99385036c4bd8632be9fc4a56297f32).
We diagnosed two clips, ran all eleven, rejected the first candidate after
the exclusion test, and repeated the suite. All eleven recordings have
been used in development. These comparisons are regression tests.
Independent validation needs a new, measured route with weak texture,
partial occlusion, slow turns and a period outside the initial view.

Ten clips have a checkerboard reference. Use matching image timestamps
and one rigid alignment over the first half-second. Never fit scale. Score
camera centers with the measured camera arm. Final error is the norm of the
mean error vector over the last half-second. Heading is the world vertical
component of the 3D rotation error vector. Attitude uses its full magnitude.
For runs including the initialization sample, the frames coincide there.
The held-frame audit counts only published poses.

The CSV gives one row per board recording. Travel and angle sum the
magnitudes of consecutive IMU-pose changes ending on frames marked held by
the final detector. Zero local travel there is by construction. The fixed
ten-second interval above includes unheld samples too. The absolute pose
targets are 3 cm RMS, 3 cm final and 2° attitude RMS.

## All eleven 15 FPS recordings

Each board recording has equal weight in the means. The heading column
compares the previous filter and the registered filter in degrees RMS. The
last two columns give position RMS in cm, final error in cm and attitude
RMS in degrees. The CSV includes previous values and the timing breakdown.

| Recording | Filter heading, before → after | Map pose | Local odometry |
|---|---:|---:|---:|
| Dec 27 original | 0.98 → 0.88 | 1.59 / 1.54 / 1.35 | 1.69 / 1.82 / 1.44 |
| Dec 28 sideways | 3.93 → 0.88 | 1.54 / 1.60 / 1.32 | 1.39 / 1.17 / 1.31 |
| Dec 28 forward | 3.38 → 1.20 | 1.68 / 1.21 / 1.65 | 1.73 / 1.19 / 1.81 |
| Dec 29 sideways | 3.05 → 1.83 | 2.36 / 0.98 / 2.12 | 2.41 / 1.52 / 2.66 |
| Dec 29 forward | 2.57 → 1.68 | 2.65 / 2.82 / 1.81 | 2.69 / 2.82 / 1.90 |
| Dec 29 continuous | 6.18 → 0.72 | 1.42 / 0.52 / 1.05 | 1.93 / 1.35 / 1.36 |
| Dec 30 continuous | 2.77 → 1.01 | 1.46 / 1.12 / 1.25 | 1.63 / 1.74 / 1.46 |
| Jan 1 blue 39 cm | 3.06 → 1.20 | 2.17 / 1.62 / 1.31 | 3.11 / 5.63 / 1.94 |
| Jan 1 print 51 cm | 1.70 → 0.99 | 2.39 / 4.43 / 1.63 | 2.39 / 4.44 / 1.63 |
| Jan 1 print 36 cm | 3.82 → 0.75 | 1.75 / 2.24 / 0.88 | 2.11 / 3.85 / 1.02 |
| **Mean** | 3.14 → 1.11 | 1.90 / 1.81 / 1.44 | 2.11 / 2.55 / 1.65 |

Before this change, mean position RMS, final error and attitude RMS were
1.89 cm, 1.81 cm and 1.43°. After undoing the yaw registration, mean
filter heading RMS is 3.01°. The registered result measures agreement with
the visual reference. It does not resolve the underlying heading error
when the scene provides no reliable reference.

The map misses the December 29 sideways attitude target and the 51 cm
final position target. The local pose also misses the 39 and 36 cm returns.
Removing delayed corrections from odometry trades absolute accuracy for
continuity during stops. In particular, the final 39 cm error grows from
1.62 to 5.63 cm in local coordinates.

The stop detector marked 11,284 published frames across the ten board
clips. As a separate check, split the matched published samples into
consecutive windows of at least 0.7 s sharing endpoints. Exclude gaps
above 0.3 s. None of the 271 windows with board-derived camera displacement
corresponding to an average speed above 3 cm/s contained a held pose. This check cannot rule out missed
creeping motion or small rotations.

The eleventh recording is the December 31 room test. The robot moved
10 cm forward and back three times along a ruler without a checkerboard.
It has no independent attitude or continuous path reference.

| Measured room | All stops RMS | Final return | Mean absolute leg error |
|---|---:|---:|---:|
| Previous | 2.38 cm | 1.06 cm | 1.53 cm |
| Corrected map | 2.38 cm | 1.06 cm | 1.53 cm |
| Local odometry | 2.49 cm | 0.75 cm | 1.50 cm |

The room produced 67 map admissions and zero accepted MSCKF feature
constraints. The separate visual motion estimator still produced output.
This recording tests fallback behavior. It cannot prove successful
visual correction of the underlying filter in a new room.

## Compute and mapping

The sequential replay used one OpenCV thread and one BLAS thread on the
AC-powered laptop. It covered 1,472 seconds, 21,773 image inputs, 146,635 IMU
inputs, 21,094 state samples and 21,086 publications. Both versions kept
the same image timestamps, peaked at 80 tracks and had zero estimator resets.
The new code rotates selected covariance rows and columns, retains a single
map transform, and reuses the existing 32-point stop check. There is no extra
image queue or additional Kalman solve. The map cloud incurs one transform
at publication. The corrected pose topic is serialized only for subscribers.

| Unpaced laptop replay | Previous | Final |
|---|---:|---:|
| Process CPU per saved state | 10.60 ms | 11.83 ms |
| Highest clip service p95 | 19.59 ms | 23.75 ms |
| Frames over 66.67 ms | 2 | 3 |
| Longest service time | 92.29 ms | 770.28 ms |
| Accepted feature constraints | 7,269 | 7,350 |
| Map admissions | 11,677 | 11,669 |

Peak sampled laptop temperature reached 100 °C. The package throttle
counter increased during the sequential tests. These separate runs mix
thermal and scheduling conditions. The CPU difference cannot be assigned
entirely to the code. On the worst December 29 frame, the image thread used
294 ms of CPU in 770 ms elapsed, with 279 ms in publication. The heading
reference took 0.073 ms. The exact source of the publication stall is open.
Averages alone would miss this risk.

The measured faces retained 41, 72 and 139 depth points at 39, 51 and 36 cm.
The revised absolute depth errors at p90 stayed at 9.66%, 13.73% and
18.78% respectively. The pooled medians were 5.07%, 8.65% and 7.83%.
All three pooled results meet the numerical limits, but these clips do
not establish three independent passes per distance. The map
admission difference came from the December 30 continuous recording.

### Paced 39 cm replay

| 1,164 publications | Previous | Final |
|---|---:|---:|
| Process CPU per saved state | 26.78 ms | 24.36 ms |
| Service p95 | 44.47 ms | 45.03 ms |
| Service p99 | 51.92 ms | 52.63 ms |
| Slowest frame | 70.11 ms | 67.79 ms |
| Frames over 66.67 ms | 2 | 1 |

The final paced and sequential state archives matched byte for byte,
including the separate local trace. The paced test peaked at 95 °C
and the package throttle counter advanced by 29. The changes in CPU
and latency are inconclusive across these laptop runs. The Pi 5 still
needs a [sustained full-system test](../raspberry-pi/budget.md). The
replay loads decoded recordings into laptop memory. Its resident memory
is unsuitable for estimating a streaming device's memory requirements.

### Recorded arrivals over ROS

The rejected forced-zero candidate delivered 1,162 of 1,164 in-span
frames despite zero reported image queue drops. There was an IMU timing
warning and a 196 ms pose gap. The map attitude error reached 1.79° RMS,
compared with 1.16° in sequential replay. That trial cannot isolate
the effect of timing from frame selection. The first worker reported
an exception on intentional ROS shutdown after saving the trace. The
worker now handles that ROS shutdown signal.

The final version verified `map → odom → base_link` against
`/openvio/map_odom` on every delivered pose. We also checked which
camera timestamps had **no pose**, since consistent transforms alone
do not guarantee continuous tracking.

| ROS 39 cm | Poses of 1,164 | Pose age p95 | Largest pose gap | Map RMS / final / attitude | Local RMS / final / attitude |
|---|---:|---:|---:|---:|---:|
| Previous | 1,164 | 183.7 ms | — | 2.17 cm / 1.63 cm / 1.31° | Single output |
| Final, first trial | 1,150 | 205.9 ms | 998.2 ms | 2.36 cm / 1.62 cm / 1.40° | 3.30 cm / 6.08 cm / 2.13° |
| Final, unchanged repeat | 1,162 | 213.3 ms | 202.7 ms | 2.54 cm / 1.61 cm / 1.52° | 3.57 cm / 6.43 cm / 2.22° |

Both final workers reported zero image queue drops. Both logged an
IMU timeline warning when a later sample was unavailable at image
processing time. In the first trial, the worker reseeded tracks and
preserved the origin once IMU coverage returned. Neither final run
incremented the package throttle counter. Peak sampled temperatures
were 83 °C and 84 °C. All 2,312 delivered transforms composed within
1e-12 m and 1e-12 rad. The added subscribers and laptop conditions
differ from the earlier ROS test. We cannot attribute these losses to
the estimator changes or claim a specific scheduling fault from these
logs. The sequential test alone overstates delivery reliability.

The [IMU timing follow-up](imu-timing.md) traces this failure. For the
historical combined publisher below, add `--no-split-imu` to the source
command in current checkouts.

**Next test** — measure sensor arrival and callback times independently
during repeated ROS runs. The current 50 ms IMU wait can expire despite
a healthy recording. Establish what delays the right bracket before
changing this bound. Hold the feature and frame budgets fixed.

## Reproduce with private recordings

Use the same ROS environment and corner cache as the [previous benchmark](mixed-depth.md).
Set `BAG` to the recording directory, `CORNERS` to its extracted board
observations and `OUT` to a new output directory. Use a separate,
unused ROS domain. Run the same command with both profile switches off
for the control. Skip the local trace option for that run.

```bash
export OPENBLAS_NUM_THREADS=1 OPENVIO_CV_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
mkdir -p "$OUT"
git show 2ec57b3:config/indoor15.yaml > "$OUT/before.yaml"
common=(--cv 1 --warmup-ms 250 --trace-map --rig-yaml config/uno_phone_rig.yaml)
python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT/before.npz" \
  "${common[@]}" --slam-yaml "$OUT/before.yaml"
python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT/after.npz" \
  "${common[@]}" --slam-yaml config/indoor15.yaml --trace-local "$OUT/local.npz"
python3 tools/benchmarking/metric_drift.py "$CORNERS" config/uno_phone_rig.yaml \
  "$OUT/before.npz" "$OUT/after.npz" --bag "$BAG" --local "$OUT/local.npz"
```

Append `--match-odom --live-mask "$LIVE"` to both replays for the two
continuous board runs and room route. Use the [ruler protocol](room-stops.md)
for room scoring. For the exclusion test append `--exclude-board "$CORNERS"
--exclude-reference` to both profile commands in a fresh directory.
For real-time testing use `--pace-15fps` separately. In the ROS replay
run `python3 tools/benchmarking/queue_stress.py worker --stall-ms 0` in
one terminal and `python3 tools/benchmarking/queue_stress.py source
--verify-frames "$BAG" "$OUT/queue.npz"` in another with the same environment.
The verifier checks timestamps and composes both poses before writing.
The standard replay array `states` represents the map output. Use
`--trace-local` to score local motion. ROS queue traces use `states`
for local odometry and `map_pose` for the corrected pose.

## Verification

The clean staged export passed 349 Python tests. The working copy passed
351 with pre-existing calibration and replay edits. The optional extra
frame limiter was unset. The phone scheduling test, firmware simulations,
relative Markdown links, ROS package build and launch argument check passed.
The frame tests include randomized full covariance matrices, repeated
absolute corrections, loss of stop evidence, mismatched timestamps and
publication with and without the new frame split.
