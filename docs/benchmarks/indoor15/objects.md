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
