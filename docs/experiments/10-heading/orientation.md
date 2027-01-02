# Indoor15 · What caused the 4.37° orientation error?

December 31, 2026 · [Live recording](../../benchmarks/indoor15/dec-30.md) · [Targets](../../benchmarks/indoor15/profile.md) · [Baseline code](https://github.com/JaideepChouhan/openvio_slam/tree/b5eb396)

The December 30 replay improved from **4.37° to 1.18° RMS**. Four of
six recordings with a checkerboard reference now meet the 2° target.
The two short December 29 clips still fail. The camera position target
also remains open. All new measurements use saved data on the laptop.

![Total angular error and signed world-Z error through the December 30 recording](orientation.png)

## Separate the estimator from its published output

We kept the 15 FPS limit, 100 Hz IMU, original startup history, camera
offset, measured mounting, 80 active tracks, 12 clones and map limits.
Replaying the same 4,709 pose timestamps reproduced the live 4.37° with
zero IMU cursor error. The 4,681 board poses in common span 314.3 s.
We use the shortest 3D rotation angle after one rigid alignment over the
first half second. No per-segment alignment or scale fitting is allowed.

| Output on the same sequence | Attitude RMS | Interpretation |
|---|---:|---|
| Gyro integration with startup bias | 7.02° | Bias errors accumulate over the run |
| Raw MSCKF | 3.67° | Local corrections leave residual tilt and heading errors |
| Prior published output | 4.37° | The gyro blend amplified the residual |
| Visual reference on all three axes | 1.55° | The transverse error increased |
| Visual reference with pitch left to the filter | **1.18°** | Current Indoor15 setting |

The old output moved one third of the way from filter attitude toward the
visual velocity observer's integrated gyro attitude, up to 2°, after the
first metric fit. Both paths use the same IMU. The observer keeps its
startup gyro bias. Its drift pulled the published orientation away from
the better estimate. Removing the blend alone was insufficient.

World X, Y and Z components of the old rotation error had RMS values of
3.27°, 0.66° and 2.82°. X is near the initial optical axis. During the
first hold the image rotated about 2.45° while the bias-corrected IMU X
integral was about 0.05°. The recording cannot distinguish camera
stabilization, mount motion or movement of the display. See the
[original optical cross-check](../../benchmarks/indoor15/dec-30.md).

During motion the filter had no long-lived view to check accumulated
heading. From 166 to 191 seconds gyro propagation contributed approximately
−5.86° about world Z, zero-velocity updates −0.12° and visual corrections
+6.45°. From 214 to 240 seconds propagation contributed +2.12° and
visual corrections −6.16°. These are sums of local rotation-vector
increments from instrumented filter calls. They diagnose disagreement,
without assigning all error to either sensor.

## What changed

This section describes the initial 65% support rule. The
[mixed-depth follow-up](../../benchmarks/indoor15/mixed-depth.md) adds
a path for smaller groups of precise matches and a bounded retry.

[AttitudeAnchor](../../../openvio_slam/estimator/attitude_anchor.py)
retains one rectified 320 × 240 grayscale view (75 KiB of pixels) and
up to 80 separate reference corners. Every 300 ms or more, it checks
forward and reverse optical flow and fits a robust homography. The
estimator never receives board dimensions, detected board corners or
reference poses.

For a plane facing the initial camera, the calibrated homography satisfies
`K⁻¹ H K ∝ R + t e_zᵀ / depth`. Translation affects the third column.
The closest orthonormal pair to the first two columns and their cross
product give the camera rotation. The known mount converts it back to IMU
axes. This approximation can fail on a tilted plane, moving objects or
mixed depths.

- Require at least 18 inliers and 65% support among bidirectional matches.
  Check spread, median reprojection, displacement, handedness and singular values.
- Reject discrepancies at or above 15°. Two successive estimates must agree
  within 2° in 3D. Discard the pending correction on a failed check or a long gap.
- Preserve the filter's component about the initial horizontal transverse
  axis. This reduces pitch errors that arise when translation and plane
  slant are difficult to separate. Slew only the world-frame correction
  at up to 3°/s, capped at 0.3° per frame. Physical turns remain unrestricted.
- Hold the last applied offset when evidence disappears. Reinitialization
  discards the reference. No pose history, extra worker or map search is required.

The [node](../../../openvio_slam/ros/vio_node.py) uses this attitude for
odometry, transforms, body-frame velocity conversion and local map alignment.
The [translation model](../../../openvio_slam/estimator/metric_motion.py)
retains its original internal rotation. This keeps the correction out of
physical movement, raw filter updates, covariance and bias estimates.
The result is relative output stabilization. It cannot provide north or
guarantee consistency away from the reference view.

## Results across recordings

| Recording | Common views | Previous → new orientation RMS | Previous → new camera position RMS | Passed visual checks / attempts |
|---|---:|---:|---:|---:|
| Dec 30 continuous | 4,681 | 4.37° → **1.18°** | 3.97 → 4.20 cm | 688 / 943 |
| Dec 29 continuous | 4,503 | 7.31° → **1.42°** | 2.86 → 2.96 cm | 726 / 904 |
| Dec 29 sideways | 1,031 | 3.61° → 3.31° | 2.76 → 2.67 cm | 11 / 208 |
| Dec 29 forward | 1,037 | 2.72° → 2.70° | 3.59 → 3.67 cm | 13 / 208 |
| Dec 28 sideways | 1,517 | 4.15° → **1.35°** | 4.92 → 4.98 cm | 233 / 304 |
| Dec 28 forward | 1,039 | 3.68° → **1.70°** | 5.32 → 5.21 cm | 131 / 208 |

Attempts include reference acquisition. Checks count individual accepted
observations before the two-observation agreement test. The two room clips
passed 141/187 and 36/198 checks. Neither has an external orientation reference.

For the comparison we replayed all eight bags on the baseline and the
three-axis prototype. We then replayed the output correction on the
same raw filter rotations and cached rectified thumbnails at the same
timestamps. The first reference is acquired on the first processed frame
after initialization. Short clips start cold and cannot recover earlier
live history. All six scored clips are development data.

## What the average hides

- The December 30 world-Z RMS fell from 2.82° to 0.91°. Peak total
  error at 240.48 s fell from 9.92° to 7.01°. During the final minute
  estimated heading changed by +0.38° versus roughly −0.001° before.
  Correcting accumulated error can move the output while the robot rests.
- The IMU origin and world velocity remain unchanged. Camera position
  includes the rotated lever arm, so orientation changes the camera
  trajectory. The December 30 final camera error rose from 6.39 to 6.80 cm.
- As a sensitivity test we excluded the projected board plus an 11-pixel
  margin from initial thumbnail corner selection. The three-axis version
  scored 4.38° and 2.45° on the December 30 and 29 continuous runs.
  Preserving pitch improved those to **2.86° and 1.81°**. The rolling
  MSCKF still saw the entire scene. The board and VIO share the same
  camera. Independent validation needs a separate reference and a
  natural scene where the starting view changes.

## End-to-end estimator replay

We verified the final code on the full December 30 sequence, starting
from recorded images and IMU packets. Against the baseline, the filter
states, final covariance, visual update decisions, metric availability,
IMU positions, world velocities and map counts matched exactly. Retained
points reached 1,337. The separately replayed correction and the integrated
output agreed within 7 × 10⁻¹⁴ in the saved state components.

The profiler timed 4,709 outputs from IMU advance to pose publication.
Service p95 was 20.07 ms, p99 was 30.66 ms and the maximum was 50.41 ms.
Zero frames exceeded 66.7 ms. The new stage used 2.95 CPU seconds total,
**0.63 ms per output on average** and 3.44 ms at p95. At 15 FPS the mean
equates to about 0.94% of a single laptop core. This includes frames
that only apply a small rotation. The profiler also sampled the prior
output quaternion for comparison. Offline service excludes transport,
queueing and other nodes.

## Did the missing frames cause the drift?

We restored every recorded image inside the original pose interval,
preserving the initial history, IMU order and right-hand IMU brackets.
The five extra image times were 107.426, 107.469, 107.540, 107.707
and 137.210 seconds. Both trials used the same 4,681 scoring poses.
We recorded the previous rotation just before the new output correction
in each pass.

| Dec 30 replay | Recorded selection | Five frames restored |
|---|---:|---:|
| Pose count | 4,709 | 4,714 |
| Raw MSCKF attitude RMS | 3.67° | 3.47° |
| Previous output RMS | 4.37° | 4.26° |
| Updated output RMS | 1.18° | 1.23° |
| Updated peak angular error | 7.01° | 5.73° |
| Updated camera position RMS | 4.20 cm | 5.27 cm |
| Updated final camera error | 6.80 cm | 8.69 cm |
| Frames over 66.7 ms in offline replay | 0 | 0 |
| Timeline resets | 0 | 0 |

At 240.48 s the updated error fell from 7.01° to 5.13° with the extra
images. The largest residual then occurred at 112.24 s. Frame selection
changed the downstream trajectory and peak errors. It explains only a
small part of the original RMS on this sequence. Processing every image
also increased position error. Keep the 15 FPS limit and test frame
selection again when working on translation.

## Real-time load on the laptop

We ran one pair of 1× ROS replays on the i7-8650U with AC power,
automatic scheduling, one OpenCV thread and one BLAS thread. The
December 29 sideways recording supplied compressed JPEGs and IMU messages
in arrival order. The camera bridge, VIO, dashboard and a local WebSocket
reader ran together on an isolated domain. This test excludes live USB,
Wi-Fi, phone capture and browser rendering. We scored seconds 8–31
of each 32 s replay. This is a short load check, below the 60 s acceptance
duration.

| Measurement | Baseline | Updated |
|---|---:|---:|
| Poses / input frames | 345 / 345 | 345 / 345 |
| VIO CPU, one logical core = 100% | 54.8% | 53.2% |
| Bridge + VIO + dashboard CPU, same units | 98.3% | 96.5% |
| Busiest VIO thread, peak one-second CPU | 48.3% | 47.6% |
| Host CPU, average across logical cores | 31.3% | 24.6% |
| Worker service p95 / p99 | 61.3 / 83.3 ms | 45.0 / 65.9 ms |
| Longest service | 116.9 ms | 99.2 ms |
| Frames over 66.7 ms | 15 | 4 |
| Pose age p95 | 190.3 ms | 166.7 ms |
| Peak sampled package temperature | 83 °C | 75 °C |
| Package throttle counter increase | 0 | 0 |

Worker time runs from dequeue through pose publication. Pose age also
includes earlier transport and queueing. The different background loads
preclude claiming a speedup. The new reference adds work.

Two of the four overruns occurred on reference check frames, both at
about 800 MHz. The 99.2 ms frame fell between checks. It consumed
41.7 ms of worker CPU and spent 48.8 ms runnable but waiting on Linux.
On another frame the ORB stage alone used 23.8 ms of CPU at about
1 GHz. Averages can conceal these bursts. We did not adjust CPU
policy, queues, thread affinity or image rate.

Unpaced back-to-back offline experiments did saturate a logical core
and increment the package throttle counter. We added pauses between
batches in the local replay harness to let the laptop cool. Those
pauses are outside per-frame timers and absent from the deployed code.
Use the [Pi budget](../../benchmarks/raspberry-pi/budget.md) and repeat
on-device under navigation load before raising the rate.

## Repeat the experiment

Use a sourced ROS workspace, the continuous recording, its saved image
timestamps from `live_trace` and the corresponding checkerboard cache.
Use the same revision for both profiles and an unused replay domain.
Disable view recovery and position correction for both trials, then disable
`estimator.attitude_anchor` for the earlier output only.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
out=$(mktemp -d)
sed 's/align_heading: true/align_heading: false/;s/confirm_stops: true/confirm_stops: false/;s/view_recovery: true/view_recovery: false/;s/position_anchor: true/position_anchor: false/' config/indoor15.yaml > "$out/after.yaml"
sed 's/attitude_anchor: true/attitude_anchor: false/' "$out/after.yaml" > "$out/before.yaml"
for mode in before after
do
    python3 tools/benchmarking/profile_mapping.py "$BAG" "$out/$mode.npz" \
        --cv 1 --warmup-ms 250 --trace-map --rig-yaml config/uno_phone_rig.yaml \
        --slam-yaml "$out/$mode.yaml" --live-mask "$LIVE" --match-odom
done
python3 tools/benchmarking/metric_drift.py "$CORNERS" config/uno_phone_rig.yaml \
    "$out/before.npz" "$out/after.npz" --bag "$BAG" --motion
```

For the restored-frame test, replace the live mask's `image_ns` array
with the original timestamps of **all** recorded `/image` messages in its
inclusive time span. Keep `--match-odom` enabled to preserve the same IMU
bracketing. Score both outputs together to intersect their timestamps.

The profiler reports the incremental stage under `stages.attitude_anchor`
and frame timing under `service`. Only the two continuous recordings have
complete startup history. For short recordings omit both mask flags.
Keep raw bags and temporary traces outside Git.
