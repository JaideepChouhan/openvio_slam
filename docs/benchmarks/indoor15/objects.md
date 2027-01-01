# Indoor15 · Measured object depth

January 1, 2027 · [Profile and targets](profile.md) · [Scale correction](sideways.md)

**The live pipeline kept up with most images but did not reliably map the
near object.** The three runs produced 1,879 map points. Only seven were
scorable inside the box face, all from one run. Keep the 15 FPS budget
and improve feature coverage and scale before increasing map density.

![Live point coverage for the board and the box, alongside frame time and pose age](objects.png)

| Box face and starting depth | All points | Scored on box | Box median / p90 error after revision | Scored on screen | Screen median / p90 error after revision |
|---|---:|---:|---:|---:|---:|
| Blue artwork, 39 cm | 525 | 0 | No estimate | 144 | 3.76 / 4.41% |
| Dark print, 51 cm | 696 | 0 | No estimate | 207 | 0.89 / 3.03% |
| Dark print, 36 cm | 658 | 7 | 17.42 / 18.96% | 218 | 0.81 / 6.35% |

The distances above identify the **starting** poses. During motion, a
point is evaluated at its own first view. Screen scores use the 23 mm
board pitch and the inner-corner rectangle. The estimated screen center
depths at the three starting poses were 87.1, 85.4 and 84.0 cm. The user
reported approximately 80 cm at the first setup. The box changed appearance
between the first and second run. Each recording contains three reported
out-and-back cycles, pooled here as a single run. We cannot claim three
independent passes at any distance. The attempted 67 cm placement obscured
the board and was excluded **before** recording. All three completed runs
are included, even those with no box points.

## Live stationary check

We ran the seven services on the AC-powered laptop with the calibrated
phone in landscape at the 15 FPS setting, 640 × 480 and a 100 Hz Uno
target. The estimator used revision [200d9b4](https://github.com/JaideepChouhan/openvio_slam/tree/200d9b4).
The dashboard had a connected client. The 30-second afternoon sample
used two-second CPU intervals, with no bag recorder running.

| Quantity | Result |
|---|---:|
| Full pipeline CPU, mean / p95 | 1.54 / 1.83 logical cores |
| VIO / dashboard / IMU, mean | 0.65 / 0.45 / 0.24 cores |
| Camera bridge / ROS bridge / phone relay, mean | 0.10 / 0.07 / 0.03 cores |
| Static transform, mean | 0.003 cores |
| End-of-window proportional memory | 391.79 MiB |
| Pose messages / timestamp rate | 407 / 14.90 Hz |
| Pose age at subscriber, median / p95 | 132.13 / 249.92 ms |
| Largest gap between pose timestamps | 240.4 ms |

The rate uses the span between the first and last received pose timestamps.
It excludes subscriber discovery time. Pose age uses the corrected
measurement timestamp and includes transport, buffering and scheduling.
It is distinct from the time spent inside a frame update. A near-target
average rate can coexist with stale poses. Other applications were active
on the host. This short stationary run does not establish the Raspberry Pi
budget or depth accuracy. There was no translation to triangulate.

```bash
python3 tools/benchmarking/profile_pipeline.py --seconds 30 --interval 2 --odom
```

## Object protocol

Use a stationary, flat printed object with its front face parallel to the
camera image plane at the starting pose. Measure its distance along the
optical axis from the lens plane. A diagonal measurement from the lens to
a low corner overstates depth. Keep a separate checkerboard fixed and
visible throughout each sideways move. Measure the board pitch at its
actual display zoom. The board supplies relative camera poses offline.
Its pixels can also be tracked by VIO, so this is a separate object score
in a scene containing a board.

For a mapped feature, take its first observed image and its rectified ray.
Use board poses at that image and at the measured starting pose to express
the ray and its camera center in the starting camera axes. Intersect the
ray with the measured front plane and project that intersection into the
starting image. Include it only if it lies at least six pixels inside the
outlined face. The resulting ray parameter is optical depth at the first
observation. No estimated depth influences object membership.

- Outline the four corners in cyclic order on the **rectified** reference
  image before examining map errors. Use its raw image header timestamp in
  integer nanoseconds. Keep the original camera matrix for rectification.
- Score both the initial estimate and the last available revision on the
  same points. Report absolute relative error at the median and p90, signed
  median error, support and missing reference matches. A zero count gives
  no accuracy result. Check sensitivity at 3 and 10 pixels of inset.
- Account for tilt, ruler placement, deformation of the support, calibration
  error and imperfect board poses. The plane model assumes a stationary
  scene. It cannot measure depth on the box top, curved surfaces or the
  background. Count each pass separately against the [profile](profile.md).

After [recording and replay](../README.md) with `--trace-map`, provide
a JSON file containing `reference_ns`, `depth_m` and `corners` (four
[x, y] pixel pairs). The [object scorer](../../../tools/benchmarking/object_depth.py)
uses exact timestamp matches and excludes missing poses.

```bash
python3 tools/benchmarking/object_depth.py "$OUT/base.npz" "$OUT/corners.npz" \
  "$OUT/face.json" --bag "$BAG" --inset-px 6
```

## Live sideways trials

### Blue box at approximately 39 cm

**Zero points reached the box face.** The user moved the chassis sideways
and back three times with motor power off. The box was close to the lower
limit of 35 cm. The display map filled with 525 points, yet the box had no
interior samples at 3, 6 or 10 pixels of inset. Its depth error is undefined.
A camera frame can show an object clearly to a person without providing
enough retained corners for this sparse map.

We scored all 525 first observations at exact image times. At reference
image 1798800890066737548 the rectified box outline in cyclic order was
(360,372), (501,365), (508,444), (361,449). Only two first observations
anywhere in the run were below row 348. A diagnostic on a pre-run image
found 37 FAST candidates in an interior rectangle but no selected ORB
features there across three passes with exclusion masks. The detector
ranks candidates across the image before the grid limits each cell.
This is evidence of a coverage problem. It cannot isolate every reason a
track failed to reach admission. No feature budget or gate was changed.

The stationary laptop board was detected in 1,225 of 1,225 images.
For the 144 points inside its inner corners, median / p90 absolute depth
error was 1.87 / 3.59% at admission and **3.76 / 4.41% after revision**.
Revision worsened this score. Using the 23 mm pitch, the starting board
center was 87.1 cm from PnP. The user's approximate screen distance was
80 cm. They disagree enough to affect the result. Scaling the board
reference to 80 cm at the starting pose gives 8.69 / 11.19% initially
and 4.75 / 6.19% after revision. This sensitivity check leaves the map
unchanged. Neither number validates the box.

Compared with the 23 mm board poses on 1,128 shared timestamps, camera
position RMS was 4.32 cm, final error 7.52 cm and attitude RMS 3.31°.
All three exceed the profile targets. Good depth on the screen alone
does not establish a reliable trajectory.

### Timing and trace method

The [live depth recorder](../../../tools/benchmarking/live_depth.py) wraps
the installed estimator for a short experiment. It observes the same
admission and revision callbacks as offline replay. It retains numeric
rays, image stamps, per-frame timing and depths in memory until shutdown.
Use it only for bounded trials. The default launch has no trace history.
To reproduce, run it **in place of** the estimator process in the same
sourced environment, with the same ROS parameter file, one BLAS thread
and one OpenCV thread. Start the bag first and stop the trace with Ctrl+C.

```bash
OPENBLAS_NUM_THREADS=1 OPENVIO_CV_THREADS=1 \
python3 tools/benchmarking/live_depth.py "$OUT/live-depth.npz" \
  --ros-args -r __node:=openvio_slam --params-file "$PARAMS"
```

The first run used a local prototype of this wrapper. The timestamp
sequence for the 1,128 recorded poses exactly matched the beginning of
the live trace. The trace continued for 26 more frames during recorder
shutdown. All admissions occurred before the end of the bag. The last
published point count and the trace agreed. The recorder stopped during
the final CPU sampling interval, so we used only the 36 complete
two-second intervals inside the pose span.

| Live measurement | Blue box at 39 cm |
|---|---:|
| Camera / pose / IMU Hz | 15.00 / 14.99 / 99.61 |
| Images without pose within pose span | 1 of 1,129 |
| Longest IMU / pose interval | 11.1 / 118.6 ms |
| Frame processing p95 / maximum | 32.49 / 169.53 ms |
| Frames over 66.7 ms | 4 of 1,128 |
| Pose age at recorder, median / p95 | 123.8 / 226.8 ms |
| Seven services CPU, mean / p95 cores | 1.36 / 1.70 |
| VIO / dashboard, mean cores | 0.56 / 0.41 |
| Additional recorder, mean cores | 0.26 |
| Peak sampled service PSS | 388.4 MiB |
| Peak sampled CPU package temperature | 83 °C |

Frame processing times cover the estimator's frame method. They exclude
image transport, rectification and waiting for IMU data. The profile had
one expired queued image. The thermal throttle counter increased during
startup, with no further increment between the first and last full CPU
samples in the pose span. The results include other host workload effects.

### Dark printed face at 51 and 36 cm

The same box was turned to show higher contrast print. The 51 cm trial
produced 696 points. With three pixels of inset there were two points
with a revised median error of 5.27%. Both fell outside the specified
six-pixel inset. We report zero usable points under the original rule.

At 36 cm the face was just inside the configured 35 cm near limit.
Median reference depth at the seven scored first observations was 37.34 cm,
compared with 46.61 cm initially and 43.47 cm after revision. Absolute
relative error fell from 20.88 / 26.27% to 17.42 / 18.96% (median / p90).
At three pixels of inset, eight points scored with 17.44% median error.
At ten pixels, four scored with 14.80% median error. All three masks miss
the 10% median target. The small sample makes these estimates uncertain.
Of 1,129 images with board detections, 1,128 supplied a usable reference
pose. Eighteen admissions shared a missing reference and were excluded
without interpolation. The other two recordings had no unmatched admissions.

The scoring inputs below use raw image timestamps and outlines on the
undistorted image, in the order recorded. The reference image is the first
valid board pose at least one second after the first estimator output.
Each line is a separate face.json file. Video and other personal data
stay on the recording machine.

```jsonl
{"reference_ns":1798800890066737548,"depth_m":0.39,"corners":[[360,372],[501,365],[508,444],[361,449]]}
{"reference_ns":1798801489696636962,"depth_m":0.51,"corners":[[322,308],[431,305],[433,378],[323,383]]}
{"reference_ns":1798801670467020996,"depth_m":0.36,"corners":[[321,355],[473,346],[478,464],[323,465]]}
```

### Compute, reliability and pose across all three runs

The laptop was on AC, with one connected dashboard client. Mean CPU uses
one logical core as 1.00. The seven services include the camera and ROS
bridges, relay, static transforms, VIO, IMU and dashboard. Recorder CPU
is listed separately. The CPU sample count is the number of complete
two-second intervals inside the odometry span. Frame time is measured in
the running estimator. Pose age is measured at the bag recorder.

| Metric | 39 cm | 51 cm | 36 cm |
|---|---:|---:|---:|
| Camera / pose Hz | 15.00 / 14.99 | 15.00 / 15.00 | 14.99 / 14.94 |
| Recorded poses / images within pose span | 1,128 / 1,129 | 901 / 901 | 1,024 / 1,027 |
| IMU samples | 8,167 | 6,607 | 7,537 |
| Maximum pose interval, ms | 118.6 | 89.6 | 203.5 |
| Frame processing p95 / max, ms | 32.5 / 169.5 | 31.5 / 105.6 | 31.8 / 92.0 |
| Frames above 66.7 ms | 4 | 1 | 4 |
| Pose age p50 / p95, ms | 123.8 / 226.8 | 124.2 / 211.1 | 125.4 / 216.5 |
| CPU samples | 36 | 29 | 33 |
| Services, mean / p95 cores | 1.36 / 1.70 | 1.35 / 1.69 | 1.43 / 1.71 |
| VIO / dashboard, mean cores | 0.56 / 0.41 | 0.57 / 0.41 | 0.59 / 0.44 |
| Recorder, mean cores | 0.26 | 0.30 | 0.31 |
| Peak sampled service PSS, MiB | 388.4 | 390.4 | 392.5 |
| Peak sampled package temperature, °C | 83 | 75 | 76 |
| Camera position RMS / final error, cm | 4.32 / 7.52 | 3.42 / 6.85 | 4.69 / 8.28 |
| Orientation RMS, degrees | 3.31 | 2.56 | 1.12 |

All runs had approximately 99.6 Hz IMU with a maximum 11.1 ms interval.
There were no estimator restarts within a run. Four images lacked poses
in total, matching the sum of expired queue entries. No overflow was
reported. The recordings do not establish a one-to-one causal relationship
between the nine slow frame updates and those four missing poses.

We stopped each recorder before stopping its estimator. All pose stamps
matched the corresponding prefix of the live trace. The traces continued
for 26, 25 and 23 frames respectively. All admissions were inside the
recorded spans, and the point counts matched the live clouds. Last revised
depths are from trace shutdown, which can include late revisions. Shutdown
logged a ROS executor exception on each of the first two trials and a
native termination message on the third after the trace was written. We
verified that the bags and traces were readable. A clean shutdown of the
instrumented node remains an engineering issue.

## Why the box was missed

An offline check on each rectified reference image counted ORB candidates
inside the same six-pixel inset, before spatial bucketing. With the whole
frame visible the counts were 0, 0 and 0. Restricting ORB to each object's
outline yielded 56, 56 and 68 interior candidates, of which the grid kept
9, 16 and 18. This artificial mask is useful for diagnosis only. It uses
knowledge of the object's position and cannot establish sustained tracking.

For a second test we replayed each full bag twice from a cold start,
using the same 250 ms warmup, input, timestamps, calibration, frame budget
and map thresholds. We excluded a fixed region around the checkerboard
from ORB and KLT in one replay. The region was computed offline from the
hull of the board across the recording, using the existing
[mask implementation](../../../tools/benchmarking/natural_replay.py).
The view anchor could still see the original image. This is a test of
feature selection, not a fully board-free navigation test.

| Starting distance | Replay mode | Total map points | Box points | Box median / p90 absolute error | Median velocity-observer depth |
|---|---|---:|---:|---:|---:|
| 39 cm | Whole frame | 680 | 0 | — | 88.9 cm |
| 39 cm | Exclude board | 63 | 0 | — | 56.0 cm |
| 51 cm | Whole frame | 762 | 0 | — | 86.5 cm |
| 51 cm | Exclude board | 105 | 29 | 20.84 / 23.44% | 38.0 cm |
| 36 cm | Whole frame | 723 | 11 | 7.58 / 17.82% | 85.2 cm |
| 36 cm | Exclude board | 1 | 0 | — | 32.2 cm |

The paired replay timestamps matched within each recording. Cold replay
does not reproduce the live queue, startup or map scheduling. For example,
the whole-frame replay at 36 cm had 11 scored points and much lower error
than the seven live points. We use the live numbers for validation.

The median observer depth describes the scene scale used for motion,
not any particular landmark. In the masked 51 cm replay the box depths
were **too short** by about 21%. At 36 cm, all 18 emitted observer
depths fell below 35 cm. Frames with a supported fit fell from 468 to 198,
and the map retained one point. Masking changes both the tracks and the
scale fit. It is unsuitable as a blanket fix. The single dominant plane
assumption warrants testing with depth variation before lowering any gate.

To repeat the offline comparison use fresh output paths for the two modes
and the same face.json for scoring. Use an isolated ROS domain and keep the
live pipeline off during timing comparisons.

```bash
export ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1
for mode in full exclude; do
  flags=()
  if [ "$mode" = exclude ]; then flags=(--exclude-board "$OUT/corners.npz"); fi
  python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT/$mode.npz" \
    --cv 1 --warmup-ms 250 --trace-map --slam-yaml config/indoor15.yaml \
    --rig-yaml config/uno_phone_rig.yaml "${flags[@]}"
  python3 tools/benchmarking/object_depth.py "$OUT/$mode.npz" "$OUT/corners.npz" \
    "$OUT/face.json" --bag "$BAG"
done
```

**Follow-up.** The [spatial selection experiment](spatial.md) uses
the recordings and face outlines above. For the historical control,
set `map.spatial_tracks` to `false` in a copy of Indoor15.

**Original experiment plan.** At the same 80-track cap, compare the existing global
ORB ranking against local candidate selection before ranking. Measure
retained near and far tracks, CPU, age and scale error together. Keep the
35 cm cutoff and the six-pixel scoring inset fixed. No tested distance
qualifies for navigation on this evidence.
