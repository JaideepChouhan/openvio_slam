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
