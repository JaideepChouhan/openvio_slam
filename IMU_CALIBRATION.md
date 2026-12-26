# IMU calibration and stationary initialization

## 1. Establish a baseline | 26 December 2026

The Uno subtracts a startup gyro bias, converts the MPU readings to SI units
and sends them over USB. The ROS publisher then multiplies acceleration by
0.9405 on this launch. The numbers below refer to the resulting /imu stream.
A calibration fitted in this domain must never be applied again to an
already corrected stream.

The first 5,975 upright samples span 59.978 s at 99.60 Hz. The largest
interval was 11.1 ms. Motor commands were not used.

| Quantity | X | Y | Z |
|---|---:|---:|---:|
| Mean acceleration (m/s²) | 0.84574 | 0.42901 | 9.90097 |
| Acceleration sample SD (m/s²) | 0.00739 | 0.00730 | 0.01090 |
| Mean angular rate (rad/s) | 0.001444 | 0.001019 | −0.002526 |
| Angular rate sample SD (rad/s) | 0.000804 | 0.000762 | 0.000763 |

The norm of the mean acceleration is 9.94628 m/s². The filter uses
9.81 m/s². The 0.13628 m/s² excess is large compared with short-term
scatter. The transverse components also include physical tilt. One pose
cannot separate tilt, gain and offset. Sample SD is not a continuous-time
noise density. The residual gyro bias is specific to this startup.

### Initialization audit

The old initializer called least squares on undefined H and b and caught
every exception. Its nominal success path also referenced undefined scale.
The three recorded replays below all hit the scale-1 fallback. Pairwise
essential-matrix translation directions have arbitrary lengths. Adding them
cannot establish a common visual scale. The node subsequently overwrote the
orientation from another acceleration buffer and zeroed the pose and velocity.
For exactly inverted acceleration the second alignment used a reflection
with determinant −1, which cannot represent a rigid rotation.

## 2. Replace the failed dynamic fallback

Stationary startup estimates tilt and the gyro bias left after firmware
zeroing. It assumes zero velocity, sets a local origin and chooses a yaw
reference. There is no moving-start solver. A single stationary pose cannot
observe absolute yaw or determine monocular translation scale.

* Use physical IMU intervals as weights. Track one mean for each sensor
  and the sum of acceleration variances online with constant storage.
  Interpolated steps add no observations. Gaps reset initialization.
* With the default config, require 3 s below 0.05 rad/s, acceleration
  scatter at most 0.10 m/s² and a mean magnitude within 0.30 m/s² of g.
  A failed window is discarded. A fresh motion event invalidates the
  estimate while it awaits camera confirmation. Expire it after another 3 s.
* For mean specific force (x, y, z), roll = atan2(y,z) and
  pitch = atan2(−x, hypot(y,z)). R_GI = Ry(pitch) Rx(roll) sends that
  direction to world +Z and has determinant +1, including upside down.
  The filter applies world gravity along −Z. The gyro bias uncertainty
  uses both averaging time and elapsed time since averaging ended.
* Require at least 15 valid KLT tracks and median displacement below one
  pixel over at least 0.5 s. Retry if texture is poor or the scene moves.
  This checks the zero-velocity assumption. Slow motion, a distant scene
  and moving foreground objects can still fool the check.

### What failed in replay

The first experiment compared the first and last images across the full
IMU window. On the first turn recording it measured 5.69 px then 2.56 px
despite low angular rate, so startup failed. A short visual check after
averaging recovered both turns. On the 30 FPS recording even the short
check initially measured 6.77–21.72 px, then eventually 0.92 px.
A quiet IMU alone cannot tell us what moved in the picture.

### Matched replay

Use the same camera configuration, zero time correction, 250 ms warmup,
one OpenCV thread and one BLAS thread in both revisions. The baseline is
061aeb4. Peak distance from the origin is a diagnostic, not trajectory
error. CPU seconds are single sequential laptop runs under changing load.
They exclude loading, ROS transport and the dashboard. No Pi speedup is
inferred. State counts expose changes in startup delay.

| Bag | States before → after | Peak m | CPU s | Fused tracks |
|---|---:|---:|---:|---:|
| rig_fps30_20261224_104014 | 584 → 421 | 0.01597 → 0.00864 | 10.05 → 9.49 | 0 → 0 |
| turn_20261220_184732 | 986 → 979 | 3.244 → 3.216 | 15.21 → 16.43 | 52 → 52 |
| repeat_20261220_185113 | 835 → 818 | 1.122 → 1.281 | 13.04 → 16.32 | 19 → 112 |
| rig_guard_20261224_105021 | 2081 → 2077 | 0.704 → 0.488 | 28.38 → 33.91 | 506 → 322 |

On the same final 15 seconds of the 30 FPS bag, peak displacement relative
to the beginning of that interval **increased from 4.52 to 9.05 mm**.
The shorter trajectory hides this regression if comparing whole-run peaks.
The first state arrived about 10 s into this bag. Rotation RMS against
tracked bearings changed from 1.09830° to 1.09825° on 821 common turn
pairs and 0.58224° to 0.58661° on 816 repeat pairs. Scoring used the
rounded first R_IC in [the timing report](TIMESTAMP_SYNC.md). Both
metrics share imagery with VIO. No external position reference was available.

Run from each checkout with ROS sourced and the bags stored locally.
Use a different output path for each run. No robot connection is required.

```bash
OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=89 python3 tools/benchmark_vio.py \
  "$BAG" "$OUT.npz" --warmup-ms 250 --cv 1
python3 tools/rotation_report.py "$BAG" "$FIT_JSON" old.npz new.npz
```

The rotation command is for the turn and repeat bags. See the timing report
for fit preparation. The replay harness also allowed empty candidate lists
and optional FPS thinning locally. Neither option affected these four runs.
The software suite passed 109 tests, excluding the serial hardware test.
