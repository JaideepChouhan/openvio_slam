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

## 3. Supported hand holds and model selection

Six orientations for fitting, four for checking. The robot rested on a
support or was held by hand with the phone attached. The angles do not have
to be exact. Each accepted hold contributes one mean vector. We rejected
transitions and checked within-hold scatter, peak rate and sample gaps.
The offline hand-hold rate limit is 0.10 rad/s. The startup limit remains
stricter because startup must estimate gyro bias at rest.

[Mean vectors and window quality](tests/data/imu_holds_20261226.csv)
use seconds from the first IMU header. Scatter is the root sum of the
three acceleration variances in m/s² and angular rate is in rad/s.
The complete recording had four gaps of 275, 275, 378 and 275 ms. None
crossed the selected windows. The diagnostic checksum counter stayed at
zero. This does not establish the physical cause of the gaps.

```bash
python3 tools/fit_imu_holds.py tests/data/imu_holds_20261226.csv
```

Fit the residual ‖s ⊙ (a − b)‖ − g with g = 9.81 m/s². The Jacobian uses
dimensionless offsets b/g and unitless gains. Each test pose is excluded
from fitting. These checks share the same sensor and session.

| Model | Fit RMS m/s² | Test RMS m/s² | Jacobian condition |
|---|---:|---:|---:|
| Original /imu | 0.08668 | 0.10844 | — |
| Common gain | 0.08582 | 0.09782 | 1 |
| Common gain and XYZ bias | 0.00578 | 0.00829 | 20 |
| XYZ gains and XYZ bias | <0.00001 | 0.01114 | 512 |

All Z components were positive. The six-parameter fit interpolates six
poses and is very sensitive to small measurement changes. For a wider
calibration, secure the sensor on a fixture and collect more independent
directions including negative Z. The four-parameter model cuts held-out
norm RMS by 92.4% within this session. It cannot verify the direction of
gravity, motion scale, or camera alignment.

### Test the corrections before adopting them

Replay used the startup code from 503d37c. The sphere experiment applied
`(a − [0.141228, 0.077769, 0.772646]) × 1.071323` once in the VIO
callback to the incoming /imu acceleration. The radial experiment set
the initial filter bias to `mean × (1 − g / ‖mean‖)` without changing
its prior covariance. Both are offline experiments only.

| Variant | Last 15 s displacement mm, 30 FPS | Turn RMS ° | Repeat RMS ° | Guard peak m |
|---|---:|---:|---:|---:|
| Stationary initializer alone | 9.05 | 1.0983 | 0.5866 | 0.488 |
| Full radial correction | 1.21 | 1.0972 | 0.6203 | 0.821 |
| Fitted sphere | 2.92 | 1.1002 | 0.6644 | 0.758 |

On the repeat recording the sphere reduced peak distance from 1.281 m to
0.400 m while rotation disagreement increased. Choosing the smallest
trajectory would reward an estimator for suppressing motion. Leave the
hardware constants out of the default pipeline. Scoring needs independent
pose measurements before claiming improved trajectory accuracy.

## 4. One-pose bias and tilt uncertainty

The initial force average also provides a scalar observation. Assuming a
stationary platform, calibrated gains and a small additive bias, the
magnitude error measures the projection of that bias onto gravity to first
order. It does not observe the other two bias components. The new MSCKF
option uses that one observation, with the original isotropic bias prior.
Set `init.condition_on_gravity` to `true` in the **loaded** slam.yaml
before starting the node or replay to reproduce this variant. The default
is false. No per-sample calibration pass or additional queue is needed.

Let m be mean specific force, n = m / ‖m‖, T the averaging duration,
D the delay until visual confirmation, B the initial per-axis bias
variance, q the squared bias random-walk density and σ the acceleration
noise density. Using a continuous-time white-noise plus Brownian bias model,

```text
V = B + q T / 3 + σ² / T        variance of the noisy mean
C = B + q T / 2                 covariance of current bias with the mean
U = B + q (T + D)               variance of current bias
b_a = n (‖m‖ − g) C / V
P_aa = U I − (C² / V) n nᵀ
P_θa = (C / g) [n]×
P_θθ = (V / g²) (I − n nᵀ) + P_yaw n nᵀ
```

The sign in the cross block follows from the body-frame right rotation
error. With fixed measured force, g [n]× δθ + δb + noise = 0. The
unobservable tangent bias and tilt are correlated. The yaw variance is
inherited from the original local-frame prior. A 50,000-draw simulation
checks the covariance blocks and bias gain, including a nonzero delay.
The model assumes constant attitude during the hold and small errors.
Gain errors, hand acceleration and thermal drift can violate it.

### Results and release choice

Compare 061aeb4 to the new initializer with conditioning enabled. Scores
use common pairs within each row. The fitted experiment used the printed
first-turn R_IC projected to a rotation, the original [0.1, 0, 0.05] m
lever arm and −47 ms camera correction on **both** revisions.

| Configuration | Common pairs | Rotation RMS before → after, degrees |
|---|---:|---:|
| Default turn | 821 | 1.09830 → 1.09681 |
| Default repeat | 816 | 0.58224 → 0.62983 |
| Fitted turn | 827 | 0.93787 → 0.93168 |
| Fitted repeat | 817 | 0.49364 → 0.49297 |

With conditioning, last-15-second displacement on the 30 FPS bag was
6.21 mm, between 4.52 mm on the original and 9.05 mm with the new
initializer alone. Guard peak was 0.580 m. The two old turn recordings
are sensitive to the mount and timing assumptions. Keep the conditioning
option off pending independent motion validation. Neither the fitted mount
nor the sphere correction is enabled by this change.

### Live stationary comparison

Two test consumers processed the same phone and IMU streams without
publishing poses or commanding motors. For each consumer measure 25 s
from first odometry, with one BLAS and OpenCV thread. Peak is distance
from its first pose. This is a short repeatability check on a resting
robot. The consumers started at slightly different times.

| Consumer | Outputs | Peak mm | End mm | CPU seconds | Resets |
|---|---:|---:|---:|---:|---:|
| 061aeb4 | 617 | 0.920 | 0.121 | 18.14 | 0 |
| New startup with conditioning enabled | 622 | 0.134 | 0.018 | 18.04 | 0 |

In a separate heavier trial with three test consumers and concurrent
replay, all test consumers reset once before initialization. The new ones
reported a 161 ms gap. The primary estimator did not log a matching
reset. That trial cannot isolate the hardware. In its subsequent 25 s,
peaks were 0.882 mm original, 1.137 mm new startup alone and 0.576 mm
with conditioning. Laptop CPU measurements under this artificial load
do not forecast Raspberry Pi throughput.

### Installed default verification

Rebuilt the ROS package and restarted just the estimator with the original
launch parameters. This starts a new local origin. The default leaves the
experimental corrections disabled. Startup took about 3.6 s from camera
initialization, including 3.001 s of physical IMU averaging. Six early
images lacked a left IMU sample and were rejected. A separate 25 s /odom
check found one publisher, 618 messages (24.72 Hz), 0.157 mm maximum
displacement relative to its first message and no estimator resets. The
IMU ran at about 100 Hz. The image worker reported zero queue drops,
although sync lag briefly reached 206 ms. These measurements are local
stationary drift, not absolute position accuracy. The staged software
suite passed 114 tests and the ROS package built successfully.

## 5. Separate scale, offset and gravity during motion

On December 27 we checked why the fitted gravity magnitude was around
9.3 m/s² while the stationary sensor reported more than 9.9. The Uno
converts counts to SI using 4096 counts/g and 9.80665 m/s². The ROS
launch then multiplies **all** accelerations by 0.9405. A gain chosen
at one pose can hide a large additive Z offset there. It also scales
changes in acceleration as the body tilts. The rig solver estimates a
constant bias, so it can absorb an offset, but the scale error remains.

Using the [ten recorded poses](tests/data/imu_holds_20261226.csv),
fit on six and measure gravity magnitude RMS error on the other four.
Correction is `(a_published − b) × s`. The offset is in published m/s².

| Model | b | s | Test RMS m/s² |
|---|---|---:|---:|
| Published | 0 | 1 | 0.10844 |
| Undo publisher gain alone | 0 | 1/0.9405 | 0.72345 |
| Firmware gain with fitted offset | 0.148845, 0.059364, 0.691486 | 1/0.9405 | 0.01918 |
| Joint sphere | 0.141228, 0.077769, 0.772646 | 1.071323 | 0.00829 |

Use the [rig extraction caches](RIG_CALIBRATION.md) with 23 mm squares
and the approximate ruler vector in IMU axes. Run from the checkout.

```bash
OPENBLAS_NUM_THREADS=1 python3 tools/check_gravity.py \
  tests/data/imu_holds_20261226.csv guard.npz train.npz repeat.npz validation.npz \
  --publisher-gain 0.9405 --arm-mm -16 50 100
```

The [diagnostic](tools/check_gravity.py) uses the same per-run hand-eye
rotation, delay and gyro path for every model. First, allow gravity and
a constant bias to float in the lever-arm fit. Then independently fix
gravity at 9.81 opposite the mean of the first two seconds of rotated
force. Set residual bias to zero and compare changes of mean velocity
between adjacent intervals of about 0.35 s against board motion. These
overlapping windows are correlated. This checks inertial consistency
before filtering and does not measure trajectory error.

| Capture | Windows | Rest published → fixed gain + offset | Fitted g published → fixed gain + offset | Velocity-change RMS published → fixed gain + offset → sphere, m/s |
|---|---:|---:|---:|---:|
| Guard | 664 | 9.992 → 9.878 | 9.365 → 9.957 | 0.07023 → 0.04949 → 0.05244 |
| First | 195 | 9.917 → 9.800 | 9.315 → 9.908 | 0.07863 → 0.04256 → 0.04534 |
| Repeat | 437 | 9.921 → 9.802 | 9.326 → 9.913 | 0.09239 → 0.08211 → 0.08542 |
| Validation | 598 | 9.942 → 9.824 | 9.260 → 9.840 | 0.13948 → 0.11704 → 0.11753 |

Both acceleration columns use m/s². Undoing the gain alone produces the
same fitted g as also removing bias, as expected with a free bias. But
its rest norms are 10.54–10.62 and fail the 0.3 m/s² startup tolerance.
The fixed-gain bias model beats the sphere on all four motion residuals.
The remaining spread includes gyro drift, camera geometry, timing,
temperature and the limited positive-Z calibration poses. Changing
world gravity to 9.3 would compensate a sensor error in the wrong frame.
No launch setting changed in this experiment.

## 6. Match the force sample to its attitude

The timeline returns the **end** of each physical or camera-split step.
The old step uses the **start** attitude for the end force. For a pure
rotation around the sensor, the sampled force is
`f₁ = −R₁ᵀ g`. The old acceleration `R₀ f₁ + g` leaks gravity into
translation. With exact samples, 1 rad/s pitch for 1 second at 100 Hz
produced 49.05 mm of false displacement. Pairing `R₁ f₁ + g` reduced
that to below 1e−12 m in [the regression test](tests/test_gravity.py).
This is a first-order integration rule. Gyro noise remains discretized
to first order. Neither physical sensor latency nor interpolation error
is removed by this identity.

For right attitude errors let D = Exp((ω − bg) dt), R₁ = R₀ D,
A = Dᵀ, B = −dt Jr((ω − bg) dt), and V = −dt R₁ [f₁ − ba]×.
Then velocity depends on initial attitude through VA, gyro bias through
VB and accelerometer bias through −dt R₁. Position gets half a step
times each velocity derivative. Simply replacing R without the gyro
bias blocks would leave the covariance wrong. Central differences
check all 15 columns in both modes.

The ROS estimator now passes the same gravity magnitude to initialization,
propagation and zero-velocity detection. Previously the detector silently
kept 9.81 even with a different configured value. This wiring error had
no effect on our recordings, which also used 9.81.

### Reproduce the candidate without changing the robot

Copy [slam.yaml](config/slam.yaml) to a trial file. Replace these two
keys **inside the existing imu section** for the recorded Uno and its
0.9405 publisher gain only.

```yaml
accel_calibration:
  offset_mps2: [0.1488448930706414, 0.05936365007298588, 0.6914856321148958]
  gain: 1.063264221158958
force_at_endpoint: true
```

The correction runs once per received IMU message on a private array,
before interpolation, startup or stationarity checks. It leaves the
published topic, recording and firmware unchanged. The filter estimates
residual bias in corrected units. Specify noise densities in those same
units. This trial held them fixed. Never apply these parameters to
precorrected data or a different upstream scale. The default remains
`null` and `false` because the moving trajectories regressed.

```bash
# Source the ROS workspace first. The first-fit mount comes from the rig experiment.
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=91
python3 tools/benchmark_vio.py validation trial.npz --warmup-ms 250 \
  --extrinsic-yaml train-info-trial.yaml --slam-yaml trial.yaml
```

The stationary 30 FPS replay used the default mount and the same 250 ms
warmup. Over the last 15 seconds (373 poses), peak displacement from
the first pose in that interval fell from 9.05 to 3.39 mm. End displacement
rose from 0.72 to 0.78 mm. Neither run fused a visual track. A stable
stationary trace is insufficient evidence of metric accuracy in motion.
