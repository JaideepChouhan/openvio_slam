# Indoor15 · Measured object depth

January 1, 2027 · [Profile and targets](profile.md) · [Scale correction](sideways.md)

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
