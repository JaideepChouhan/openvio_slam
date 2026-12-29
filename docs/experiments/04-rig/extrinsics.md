# Camera–IMU calibration and frame delivery

## 1. Verify what reaches VIO | 24 December 2026

The rigid transform maps optical coordinates into IMU coordinates. For a point,
`x_I = R_IC x_C + p_IC`, where `p_IC` is the optical center in IMU metres.
The installed [mount file](../../../config/extrinsic.yaml) lists **zero calibration frames**.
Its identity rotation and (0.10, 0, 0.05) m are placeholders. Keep the old
[rotation experiment](../02-timing/synchronization.md) separate from a metric transform.
The legacy hand–eye script supplies relative motions as poses and sets every
IMU translation to zero. Its saved translation is about 6.85 m long. A gyro
alone cannot recover general platform translation.

### Signal path and baseline

* Phone → HTTPS port 8443 `/phone/` → JPEG over WSS → local rosbridge on 9090
  → `slam_project` bridge → BGR8 `/image` + `/camera_info` → VIO.
  Camera output is 640×480 at JPEG quality 0.82. The phone clock uses low-RTT
  host probes. Browser presentation time can still lag exposure.
* USB serial at 115200 baud → Arduino sample clock → `/imu` at about 100 Hz.
  The launcher multiplies accelerations by 0.9405. Mean acceleration magnitude
  near 10 m/s² at rest merits a multi-orientation bias and scale check.
* [Estimator settings](../../../config/slam.yaml) take precedence over the launcher's
  fallback values. The tracker targets 80 features, replenishes below 50,
  uses a 4×5 grid and keeps tracks of length ≥3. The filter retains 12 clones
  and assumes 0.5 px pixel noise. Planar constraints are off. The dashboard
  on 8080 with WebSocket 8765 caps its own preview at 10 FPS. With no viewers
  the dashboard now skips JPEG encoding entirely.
* `rig_fps15_20261224_102511` recorded the previous phone page while stationary.
  It contains 3,079 IMU samples and 400 decoded frames. All 400 have matching
  odometry stamps. Topic subscriptions start at slightly different times.
  Median frame spacing was 70.1 ms. Median / P95 age at recorder receipt was
  80.9 / 120.3 ms for images and 102.3 / 172.0 ms for odometry. This measures
  delivery relative to the source header. It excludes unknown exposure delay
  and says nothing about trajectory accuracy.

### Defects found and changes

1. A portrait source was scaled with the output dimensions before a 90° canvas
   rotation. For a 480×640 input the old draw left 80 black pixels per side,
   cropped top and bottom and distorted feature angles. Both December 20 turn
   bags and the new 15 FPS baseline show black side bands. The v8 phone page
   scales the unrotated source correctly. Recheck intrinsics after this change.
2. The phone now requests 30 Hz and uses fresh video callbacks with a fractional
   publish schedule, falling back to a timer when unavailable. Select 15, 20,
   24 or 30 live. Default remains 15. The phone logs source rate and network
   skips under load. The cap cannot force the sensor to deliver faster.
3. A host clock step of about +420 ms during the live session left the IMU
   behind the newly synchronized phone for tens of seconds. The mapper now
   detects wall-clock changes against monotonic time and rebases old anchors.
   A backward step suppresses overlapping stamps until time catches up. The phone
   discards obsolete offsets on a low-latency clock jump. Exclude clock steps
   from calibration runs. A genuine timeline gap still requires reinitialization.
4. The launcher used to pass `camera_time_offset_ms` to the IMU publisher.
   It now reaches the VIO consumer. Keep zero until the current capture mode
   has been measured. Never apply a correction at both ends.

### Repeat the data collection

With ROS sourced, the full stack running and the phone ONLINE, use a fresh
output directory outside git. The recorder uses raw serialized messages and
a short pre-trigger buffer. It never publishes control messages.

```sh
python3 tools/recording/rig_capture.py ~/slam_ws/fps_trial --rate 0 --seconds 30
python3 tools/diagnostics/timing_report.py ~/slam_ws/fps_trial
node tests/integration/phone_fps.js
python3 -m pytest -q tests/unit/test_sync.py
```

The JavaScript test feeds an ideal 30 Hz source through the real scheduler
and checks 10, 15, 20, 24 and 30 FPS, backpressure, clock expiry and the
portrait draw dimensions. Real camera throughput must be measured separately.
Raw images, bags and host-specific connection details stay local.

## 2. Compare new delivery and reprocess the old bags

The v8 picture fills the canvas. `rig_v8_20261224_103350` contained 496
images, 494 matching odometry messages and 3,198 IMU samples. There were
no non-increasing stamps. The recorder joined the IMU topic later, so 458
images lie inside its recorded IMU span. This was a live delivery test, with
other jobs running on the laptop. It cannot isolate a single cause of jitter.

| Live recording | Median spacing | Image median / P95 age | Odom median / P95 age |
|---|---:|---:|---:|
| Previous phone page | 70.1 ms | 80.9 / 120.3 ms | 102.3 / 172.0 ms |
| v8 | 70.1 ms | 49.5 / 128.6 ms | 69.9 / 156.4 ms |

Median image age fell 39%. Image P95 rose 8.3 ms. Both observed streams
delivered roughly 14.2 FPS. The browser can select a cap above the actual
supply. A fast estimator cannot manufacture fresh frames. The phone's
source counter and congestion skips help distinguish those cases.

### Why we rejected an attractive shortcut

Assume that the old K described a full 4:3 image before the old canvas warp.
Then scale the first two rows about the image center by 0.75 and 4/3. This is
a testable assumption. It could be wrong if the original lens calibration
already included resampling or if the phone used another camera mode.

I ran both December 20 rotation bags with a 250 ms warm-up, a single native
thread per pool and three variants. Every column uses identical image pairs
and the same original ray-based reference per recording. The first column
uses the original turn-derived rotation, −47 ms and the placeholder lever arm.
The second changes only K. The third also refits orientation and time (−50 ms)
on the first run with that K. The repeat is independent.

| Rotation RMS, degrees | Prior experiment | Warp K | Warp K + refit |
|---|---:|---:|---:|
| turn_20261220_184732, 827 pairs | 0.938 | 0.981 | 0.966 |
| repeat_20261220_185113, 834 pairs | 0.489 | 0.582 | 0.564 |

The fixed reference itself depends on the original K. A second diagnostic,
the held-out gyro versus tracked-ray rate RMS after each fit, also worsened
from 0.244 to 0.300 rad/s on the first run and 0.093 to 0.130 on the repeat.
Fused tracks rose from 114 to 388 on the repeat with the warp alone.
More accepted tracks can coexist with worse alignment. These are internal
consistency tests without surveyed poses. No legacy correction is enabled.

To reproduce, start with the [rotation replay](../03-msckf/consistency.md).
Add `--portrait-v7` to `tools/benchmark_vio.py` for column two. For column
three also refit with `tools/estimate_time_offset.py --portrait-v7`, use
that R_IC with the same p_IC, and supply the fitted time via
`--camera-shift-ms`. Run `tools/diagnostics/rotation_report.py` on the three traces
together with the unchanged original fit and original K. Its optional
`--portrait-v7` changes the reference and is omitted for the table above.

## 3. Estimate a complete transform with a fixed board

Use a flat target with a white border. Count **inner corners**. For an 8×6
pattern the full checkered area spans 9×7 squares. Measure the long side in
millimetres and divide by nine. At 23 mm per square that edge is 207 mm.
Printing and screen zoom can change the size. A monocular image alone cannot
verify the physical length. For a screen target, open `/target.html` on the
laptop dashboard, enter full screen, measure, then leave the view unchanged.

Secure the board and rigidly mount the phone. Keep the camera mode and screen
orientation fixed. With motors idle and cables clear, hold still for at least
seven seconds, then move the **whole unit** by hand for 45–55 seconds. Keep
all corners in view. Combine gentle roll, nod and left/right turns at varied
speeds with short pauses, sideways and depth changes. Avoid motion blur. End
still. Repeat independently with a different motion sequence.

```sh
python3 tools/recording/rig_capture.py ~/slam_ws/board_train --seconds 65
python3 tools/recording/rig_capture.py ~/slam_ws/board_repeat --seconds 65
# Example only. Substitute the measured square size.
python3 tools/calibrate_rig.py extract ~/slam_ws/board_train /tmp/a.npz --square-mm 23
python3 tools/calibrate_rig.py extract ~/slam_ws/board_repeat /tmp/b.npz --square-mm 23
python3 tools/calibrate_rig.py fit /tmp/a.npz /tmp/b.npz --report /tmp/fit.json
python3 tools/calibrate_rig.py fit /tmp/a.npz /tmp/b.npz --refit-intrinsics \
  --report /tmp/refit.json --candidate /tmp/rig.yaml
```

1. Store subpixel corners and inertial samples locally. Use the supplied
   plumb-bob camera model or fit K and distortion on the first run only.
   Solve each board pose with PnP. Exclude views above 2 px RMS or behind
   the camera. Keep roll within about 60° of the first view to disambiguate
   the ordering of a symmetric target.
2. Integrate bias-corrected angular rates on SO(3). Match visual and inertial
   rotation vectors over roughly 280 ms intervals with robust nonlinear
   least squares. Optimize R_IC and the signed shift added to each camera stamp.
   A single rotation axis cannot fix all three orientation parameters.
3. Let G be the initial gyro frame and W the board frame. PnP gives the
   board center `t_CW`. Up to a constant, the measured camera center is
   `p_GC = -R_GI R_IC t_CW`. Gyro propagation supplies R_GI. With measured
   specific force a, constant accelerometer bias b and gravity g,

   `p_GC(t) = p0 + v0 t + ∫∫ R_GI (a − b) dt² + g t² / 2 + R_GI p_IC`.

   Difference neighboring interval velocities at actual image times, around
   350 ms apart. The unknown initial position and velocity cancel. Fit p_IC,
   b and g together. Inspect the singular values for translation after
   projecting out the nuisance bias and gravity columns. Translation residuals
   are changes in velocity in m/s. They are not position errors.
4. Transfer the first transform and time shift unchanged to a second bag.
   Compare its residual against zero and the default lever arm with the same
   rotation and shift, fitting only gravity and bias for each comparison.
   Independently refit the second run to measure repeatability. The screening
   limits in `review()` are engineering checks. Even a pass needs a ruler check
   of the lever arm, repeatable mounting and evaluation under actual motion.

A successful candidate is opt-in. `--rig-yaml` in the replay and `rig_yaml:=`
in the launcher apply the same K, distortion, mount and signed time shift.
The launcher updates both static TF and VIO under the identity IMU-to-base
assumption. The profile takes precedence over individual launch values.
Use only with matching lens, image rotation, size and mount.

```sh
python3 tools/benchmark_vio.py ~/slam_ws/board_repeat /tmp/check.npz --rig-yaml /tmp/rig.yaml
ros2 launch openvio_slam openvio_slam.launch.py rig_yaml:=/tmp/rig.yaml
```

The deterministic synthetic test uses 100 Hz inertial data, 15 FPS images,
known translation (82, −26, 49) mm, −46 ms timing and 0.025 px corner noise.
It recovered (82.14, −25.84, 49.02) mm and −46.03 ms. The independent motion
changed the estimate by 1.28 mm and 0.092°. These check implementation and
sign conventions in a controlled model. Gyro drift, rolling shutter, scale
error, target motion and lens changes can dominate physical measurements.

### Physical setup and higher FPS trial

The operator confirmed the same hardware, requested 30 FPS on v8 and reported
23 mm squares. The live view changed from sideways to upright on reconnect.
All 48 inner corners were detected. Keep the upright stream separate from
the earlier rotated/cropped recordings even on the same mount. An image
rotation also changes the optical frame used by R_IC.

`rig_fps30_20261224_104014` used the rebuilt stack, upright feed and the
original tracker budget. Median image interval fell to 40.2 ms (about 24.9 FPS
from median spacing), with P95 46.1 ms and a maximum gap of 159.1 ms.
Image age was 47.8 / 66.5 ms median / P95. Odometry age was 68.7 / 153.5 ms.
All 672 decoded images matched odometry timestamps, with 42 additional odometry
samples outside the recorded image span. This is a short throughput trial with
a stationary IMU. The scene, lighting, orientation and camera negotiation
differ between trials. It demonstrates throughput potential without proving
sustained tracking accuracy or a single cause of the rate change.

The ROS package rebuilt successfully. 82 software tests passed, including
a simulated profile round trip from the solver through the TF parameters.
The standalone phone scheduler test also passed. The serial protocol script
is excluded from automated runs while the live driver owns the USB device.

## 4. Two failed pickups exposed a sensor fault

Two captures failed even though the camera connection stayed live. After
the first failure, reopening the Uno serial connection restored normal
gravity and a stationary gyro near zero. The problem recurred on movement.
Both bags are excluded from extrinsic fitting.

| Local capture | Largest IMU gap | First 100 / last 200 median ‖a‖ (m/s²) | Samples over 30 m/s² |
|---|---:|---:|---:|
| rig_train_20261224_104121 | 714 ms | 9.987 / 39.987 | 65.96% |
| rig_first_20261224_104514 | 113 ms | 9.968 / 39.962 | 91.47% |

An acceleration triplet near zero or (−0.0023, −0.0023, −0.0023) preceded
the transition. In the latter case each component looks like a raw −1
count. Afterwards even at rest the gyro read around (−0.11, 0.24, −0.03)
rad/s. A packet checksum can be correct when the sensor read was wrong.
A fourfold gain change is consistent with lost sensor range configuration.
We did not observe the old register contents during the fault. An intermittent
power, ground or I²C connection remains a possible physical cause. A software
accelerometer multiplier would hide the symptom and corrupt healthy samples.

### Controller changes and checks

The repository Uno sketch previously consumed 14 bytes without checking
the I²C transfer and assumed ±8 g and ±2000 deg/s persisted. The new
[guard](../../../firmware/robot_controller/mpu_guard.h) checks the transfer, rejects empty
blocks and verifies both range fields after each burst. It also protects
bias estimation. A failure stops motor output, interrupts packets, tries
initialization again and discards stale commands. The gap forces estimator
reinitialization. Existing stationary gyro bias survives recovery so motion
is not accidentally absorbed as bias. Persistent faults require a physical
inspection with power disconnected.

```sh
g++ -std=c++11 -Wall -Wextra -Werror tests/integration/mpu_guard.cpp -o /tmp/mpu-test
/tmp/mpu-test
arduino-cli compile --fqbn arduino:avr:uno firmware/robot_controller
```

The simulated bus tests cover short transfers, NACKs, missing bytes, all
zeros, all ones, loss of either range and a return to valid data. The
installed Uno program differed from the repository sketch. We saved a local
backup of its 32 KiB flash before the operator-approved upload with
motor power off. A later check found that the requested EEPROM read
returned the first 1 KiB of flash. The December 24 EEPROM file is
invalid. See the [December 26 recovery study](../06-reliability/gaps.md) for the
subsequent verified read-only EEPROM backup. The new image uses the repository's 43-byte
stream, ASCII motor commands and CAL. The previous binary command extensions
are absent. No motor operation was tested. The uploader verified all 10,296
bytes of the new application. On restart the IMU provided about 100 Hz,
9.99 m/s² and a near-zero gyro at rest.

## 5. Keep camera geometry stable across browser changes | 24 December 2026

### Locate the first bad pixels

The same mount produced a good morning image and a sideways, stretched
checkerboard after reconnecting. Switching v8 to 15 FPS did not clear it.
The incoming JPEG already contained the distortion. Decoding that JPEG
locally and comparing with the simultaneous ROS BGR8 image gave identical
pixels. Rotating at the ROS bridge would have left the stretch in place.

For a nearly front-facing board, measure the median horizontal and vertical
neighbor vectors in **board coordinates**. The table uses the length of the
median column vector and the median length of row steps. The ratio is row
spacing divided by column spacing. A tilted board or perspective can change
this number, so use it as a diagnostic with a fixed target. It cannot verify
the physical square size or determine which end of a symmetric board is up.

| View | Board samples | Column step, px | Row step, px | Ratio |
|---|---:|---:|---:|---:|
| Morning upright recording | 75 | 31.57 | 31.42 | 0.995 |
| v8 after reconnect, 30 selected | 1 | 17.42 | 30.75 | 1.765 |
| v8 after selecting 15 | 10 | 17.39 | 30.71 | 1.767 |
| v9 at 15 | 10 | 22.94 | 22.82 | 0.995 |
| v9 after switching to 30 | 10 | 22.94 | 22.87 | 0.997 |

The board framing differed across sessions. Compare the ratios and row
directions rather than absolute sizes. The bad frame had rows tilted 87°
from horizontal. The v9 higher-rate sample measured 0.7°. The keyboard below
the board confirmed the image was upright. At both v9 settings, 16 of 16
matched JPEG and ROS frames agreed pixel for pixel.

### Explain the rotation and stretch together

The v8 scheduler read video dimensions once. We ran that scheduler from
`3801de5` with an initial 480×640 video, then supplied 640×480 before the
first draw. It rotated +90° and drew the new pixels into a 480×640 rectangle.
The axis scales were 480/640 and 640/480. Their ratio was 16/9, or 1.778.
When metadata stays current v8 can look normal. Its preview showed the
source video, which could also hide an incorrect outgoing canvas.

The v9 diagnostics later observed 640×480 → 480×640 → 640×480, with the
display dimensions and screen angle changing at different times. This
supports the reproduced failure mechanism. v8 had no such telemetry, so
the exact event that triggered the earlier failure remains unknown.

### Keep a calibrated output across changes

* The [phone page](../../../web_controller/static/phone/index.html) draws from the
  current VideoFrame display size when available and reads current video
  dimensions on the fallback path. The preview is the actual outgoing
  canvas. Two selected frames are skipped after a geometry change.
* A landscape frame gets no extra turn. For portrait pixels on a landscape
  screen, the screen angle selects the turn direction. Drawing uses one
  scale on both axes. Ambiguous portrait orientation or a mismatched aspect
  pauses publication. The relay logs dimensions and angles on changes.
* The default output stays 640×480. For another calibrated landscape raster,
  give the same complete rig YAML to the relay and ROS at startup. The
  estimator rejects mismatched initial CameraInfo and incompatible image
  layouts before consuming IMU data. Replay checks the profile and image
  sizes as well. Keep one calibration per session. A lens, field of view,
  zoom or mount change can invalidate calibration even at identical sizes.

Run the first two commands in separate terminals with ROS sourced. Omit both
profile options for the default setup. Run the checker with a stationary,
nearly front-facing board after the phone connects. It writes no camera data.

```sh
python3 tools/phone_relay.py "$LAPTOP_IP" --rig-yaml "$RIG"
ros2 launch openvio_slam openvio_slam.launch.py rig_yaml:="$RIG"
python3 tools/diagnostics/check_camera_geometry.py --board 8 6 --samples 16
node tests/integration/phone_fps.js
python3 -m pytest -q tests/integration/test_camera_geometry.py
```

### Throughput and regression checks

The stationary v9 estimator processed 376 frames in a 25 s interval at the
15 FPS setting. After switching to 30 and loading the rebuilt estimator,
a fresh probe measured 24.79 JPEGs/s, 24.78 decoded images/s, 24.76 odometry
messages/s and 99.63 IMU samples/s from header times. The earlier 30 FPS
trial also delivered about 25 FPS. These measurements do not establish why
the phone fell short of 30.

| Stationary trial | Delivered FPS | VIO CPU | Six processes combined |
|---|---:|---:|---:|
| Earlier 15 FPS recording | ~14.2 | 47.5% | 109.7% |
| v9 with 30 selected | ~24.7 | 65.8% | 146.9% |

100% means one logical CPU. The means use five 5 s samples for the earlier
trial and three for v9. They include VIO, IMU, camera bridge, rosbridge,
dashboard and phone relay. They exclude monitoring, recording, browser and
phone costs. Background work and camera modes differed. A controlled
comparison would alternate caps on the same page and scene.

We replayed `turn_20261220_184732` with a 250 ms warm-up, zero shift and
one native thread per pool before and after the changes. All 1,034 images
synchronized. Timestamps and feature decisions matched, with zero maximum
absolute difference in the 986 state samples and final covariance. Replay
starts downstream of the phone. It checks compatibility with existing
images and cannot establish new motion accuracy. The live IMU still had a
packet interruption and VIO reset its origin. Startup also reported a
scale-1 initialization fallback. Investigate continuity before attempting
another moving calibration run. No new extrinsics were applied.

The ROS build, phone scheduler tests and 90 software tests on the isolated
commit snapshot passed. The USB protocol test stayed excluded while the
driver owned the device. After the estimator restart, additional sensor-gap
resets occurred without a matching serial timeout warning. Check both
timestamp streams before assigning all resets to the Arduino.

The follow-up [stationary sensor gap study](../06-reliability/gaps.md) traces the resets and tests recovery.

## 6. Resume after the sensor and host fixes | 26 December 2026

The operator measured 207 mm across nine squares. We use 23 mm pitch
with 8×6 inner corners. The phone remained mounted and the target stayed
fixed. A stationary [geometry check](../../../tools/diagnostics/check_camera_geometry.py)
found all 48 corners on 12 of 12 views. Decoding the phone JPEG reproduced
the ROS pixels exactly on all 12. Horizontal and vertical steps measured
21.67 and 21.53 px, with 1.3° row tilt. The v9 stream was upright.

The 9 s preflight observed 640×480 images at 24.96 Hz, IMU at 99.63 Hz
and odometry at 24.95 Hz. The longest IMU header interval was 11.1 ms.
All observed streams had continuous DDS sequences. There was still host
jitter, with a 273.54 ms maximum odometry callback interval. Fit against
sensor header time. The Uno reported zero retries and zero full recoveries.

### Historical control

Keep the two December 24 gain failures excluded. The subsequent
`rig_guard_20261224_105021` bag contains 8,667 IMU samples, 2,169 images
and 31.49 s above 0.1 rad/s. A half-resolution board search with
full-resolution refinement found 2,132 boards. With the recorded camera
model and a provisional 23 mm pitch, 2,086 poses passed reprojection
checks. The camera-to-IMU time correction was −43.55 ms and median
rotation residual was 0.61°. Estimated gravity was 9.38 m/s², outside
the solver's ±0.35 m/s² tolerance around 9.81. Refitting the lens on that
bag gave −44.29 ms and 9.38 m/s². Keep it as a control. A small image
residual alone cannot validate the distance between the two sensors.

## 7. Two new fixed-target motion recordings

The laptop and board stayed fixed. Only the chassis, IMU and mounted phone
moved. The operator alternated turns, nods, rolls and small translations
in the first run, then repeated the axes in separate groups after reconnecting
the phone. Each capture used a 7 s rolling buffer followed by 66 s from
the motion trigger. The first seconds were supported at rest for initialization.
We did not require steady hands while moving.

| Measurement | First | Repeat |
|---|---:|---:|
| Recorded IMU samples | 7,272 | 7,273 |
| Longest IMU header interval | 11.1 ms | 11.1 ms |
| Full checkerboards / decoded images | 1,615 / 1,616 | 1,785 / 1,785 |
| Median / max image interval | 40.5 / 906.2 ms | 40.2 / 119.3 ms |
| Images within recorded IMU span | 1,615 | 1,785 |
| Time above 0.1 rad/s | 18.45 s | 30.36 s |
| Accepted PnP poses | 1,601 | 1,727 |
| P95 reprojection error | 0.313 px | 0.411 px |
| Rotating image pairs / active translation windows | 335 / 195 | 599 / 437 |
| Signed correction added to image time | −72.04 ms | −45.76 ms |
| Camera center in IMU axes, mm | (−42, 53, 75) | (−78, 36, 88) |
| Fitted gravity, m/s² | 9.295 | 9.308 |

A phone call interrupted the first stream after motion. The last gyro speed
over 0.1 rad/s occurred at 62.24 s. Cutting both streams at 65 s left the
same 335 rotation pairs, 195 translation windows, time estimate and lever
arm. The later interruption filled the live IMU queue. VIO reset once on
reconnection and initialized before the repeat. All eight matched phone
and decoded samples after reconnect had 48 corners and identical pixels.

### Hold the first solution fixed

With the recorded lens model, training on the first run and evaluating the
repeat gave a 0.625° median relative rotation residual. Median velocity-change
error fell from 0.03277 m/s with the placeholder and 0.02968 m/s with zero
lever arm to 0.02601 m/s with the fitted arm. However, independently fitting
the repeat changed the rotation by **5.64°**, timing by **26.28 ms** and
camera center by **41.84 mm**. All exceeded the existing limits of 3°,
12 ms and 25 mm. Both gravity estimates also failed. No profile was installed.

Three offline checks examined sensitivity.

* Refitting the lens on the first run only brought the discrepancies to
  3.22°, 27.13 ms and 34.78 mm. Better corner reprojection still left
  all three checks failing.
* Applying the [static sphere model](../05-imu/calibration.md) to both IMU
  arrays before fitting brought gravity to 9.960 and 9.969 m/s². The
  camera centers still differed by 41.81 mm. The rotation and timing
  estimates use the gyro, so this correction cannot change them.
* With the first-run lens refit, increasing the rotation pair spacing
  from 0.28 to 0.60, 1.00 and 1.50 s gave rotation differences of
  1.26°, 1.34° and 1.36° respectively. Even at 1.50 s the offsets
  differed by 14.27 ms. These are exploratory checks on the same data.
  We kept the original solver settings and acceptance limits.

## 8. Separate mounting and timing in replay | 26–27 December 2026

We replayed each evaluation bag four times, with the recorded lens model,
250 ms warmup, one OpenCV thread and one BLAS thread. We froze the first
December 26 fit and changed only what the estimator received. Baseline
uses the repository placeholder with zero time correction. Mount uses
the fitted rotation and translation with zero time correction. Time uses
only the −72.043 ms correction. Both applies the full experimental fit.

To compare identical image timestamps, convert every estimated IMU pose
to a camera pose using **one common** first-run mount. Solve the board
pose from each frame, then align the two trajectories with a rigid transform
from their first 0.5 s of common samples. No scale fitting or subsequent
realignment. Each row reports RMS disagreement with the board. The board
shares the camera stream with VIO and the evaluation mount has uncertainty.
These numbers are a consistency check, with no external motion capture.

| Input | Repeat position / angle, 1,633 frames | Guard position / angle, 1,992 frames | Repeat / guard fused tracks |
|---|---:|---:|---:|
| Baseline | 51.29 cm / 22.84° | 14.39 cm / 4.22° | 179 / 322 |
| Mount | 10.22 cm / 5.47° | 24.63 cm / 6.50° | 364 / 740 |
| Time | 44.38 cm / 9.36° | 21.61 cm / 25.86° | 131 / 426 |
| Both | 14.87 cm / 10.52° | 27.95 cm / 16.30° | 370 / 999 |

The mount alone improved the new repeat. Adding the time shift made
both position and angle worse than the mount alone on both recordings.
The older control degraded even with just the mount. Its 999 fused tracks
in the combined trial illustrate why counting updates cannot establish
accuracy. Neither the new mount nor the fitted delay became a default.
All runs were offline. Laptop load varied, so we draw no CPU or Pi
speed conclusions from the replay times.

The operator estimated the lens about 50 mm left of the IMU. Firmware
uses X forward, Y left and Z up. The initial +53 mm Y fit agrees with that
observation, while the repeat gave +36 mm and the older control +90 mm.
A lateral measurement cannot determine the length of the full vector.

## 9. Power state and independent validation | 27 December 2026

After a cold start, the same phone, mount and 23 mm target were confirmed.
The phone requested 30 FPS. All 12 matched JPEG and 640×480 image pairs
had identical pixels and the full checkerboard. The IMU and estimator
used their local transport profiles. VIO initialized after 3.001 s.

### Check power before changing feature counts

The stationary rig started on battery. The operator connected the laptop
charger without changing the phone settings or scene. Two 12 s timing-only
probes measured rates from header timestamps within each subscription.

| Laptop state | IMU Hz | Odom Hz | Odom age P95 | Longest IMU header interval |
|---|---:|---:|---:|---:|
| Battery | 99.58 | 8.14 | 456 ms | 11.1 ms |
| Charger connected | 99.61 | 24.63 | 203 ms | 11.1 ms |

The median reported CPU frequency across cores was sampled once a second.
The median of 15 readings on either side of the power change rose from
0.8 to 2.0 GHz. The estimator then processed 250 frames in 10 s with no
increase in its queue drop counter. This is one power transition, with
changing host load. Keep power state, temperature and clock behavior
in the benchmark log on the Pi. No controller, queue or feature settings
were changed during this check.

### Compare against the physical mount

The operator confirmed approximately +50 mm left and +100 mm up. These
are components in the assumed IMU axes. We initially withheld the fore-aft component
to check how well the solver could infer it. The [offline measurement check](../../../tools/diagnostics/check_rig_measurements.py)
fits each recording independently. It subtracts the contributions of the
two supplied components from the velocity-change observations and solves
for forward offset, bias and gravity. It also reports the unconstrained
solution and residuals. Ruler values are treated as exact only for this
sensitivity test. Nothing is loaded into the running estimator.

```bash
python3 tools/diagnostics/check_rig_measurements.py --left-mm 50 --up-mm 100 \
    train.npz repeat.npz guard.npz validation.npz
```

Use the checkerboard extraction caches from section 3. Positive X points
forward. Negative X places the camera behind the IMU.

The operator subsequently estimated the lens 16 mm behind the sensor.
Adding `--forward-mm -16` checks the complete ruler vector
(−16, +50, +100) mm, about 113 mm in length. The sensor board center
and outside of the lens are only proxies for the actual sensing centers.
The following table compares each free fit with that measurement.
The constrained X column uses only the Y and Z measurements.

| Capture | X with Y,Z fixed | Free fit distance from ruler | Gravity with XYZ fixed | Median velocity-change error free → XYZ fixed |
|---|---:|---:|---:|---:|
| Dec 24 guard | −12 mm | 43 mm | 9.365 m/s² | 0.02234 → 0.02351 m/s |
| Dec 26 first | −44 mm | 36 mm | 9.315 m/s² | 0.01328 → 0.01349 m/s |
| Dec 26 repeat | −74 mm | 65 mm | 9.326 m/s² | 0.02141 → 0.02283 m/s |
| Dec 27 validation | −46 mm | 54 mm | 9.260 m/s² | 0.03225 → 0.03381 m/s |

The residual changes little even when the fitted position moves several
centimetres. Fixing the entire vector still leaves gravity low on every run.
Treating the translation as the only unknown cannot resolve this discrepancy.

### Evaluate a new motion sequence

The independent 72 s recording contained 7,165 IMU samples and 1,788
images. All images had 48 detected corners, 1,730 passed pose screening
and 1,787 were inside the IMU span. Maximum header intervals were 11.1 ms
for IMU and 78.0 ms for images. No reset occurred during capture.
The fitted delay was −44.74 ms, within 1.03 ms of the December 26 repeat.
The free position was (−54, +46, +62) mm and gravity was 9.197 m/s².
Relative to the repeat, the rotation changed by 4.15° and translation by
36.66 mm. Both fail the original repeatability checks.

For the following replay all variants use the recorded lens model.
The common scoring transform uses the first December 26 rotation
and the new ruler translation. This changes the position reference
slightly from section 8. We align on the first half second only.
The two measured-arm rows keep that first rotation and replace the
translation in the estimator. The final delay comes from the December 26
repeat, chosen after inspecting the new timing estimate. Treat that row
as exploratory.

| Estimator input | Position RMS | Angle RMS | Fused tracks |
|---|---:|---:|---:|
| Default mount, 0 ms | 26.26 cm | 7.97° | 387 |
| First fit, 0 ms | 15.70 cm | 27.71° | 811 |
| First fit, −72.04 ms | 37.61 cm | 8.60° | 861 |
| Measured arm, 0 ms | 28.53 cm | 22.37° | 748 |
| Measured arm, −45.76 ms | 14.83 cm | 18.11° | 986 |

All five traces share 1,635 board observations. The lowest position
error came with more than twice the baseline angle error. **Keep the
experimental profiles offline.** The falling position error by itself
would hide an orientation regression. The next useful check is to
compare gyro-only attitude with attitude before and after each visual
update on these same frames. That can isolate where the discrepancy
grows without another hand-held run.

The isolated checkout passed 132 Python tests and the phone scheduler
check. The six calibration tests passed again after adding the signed
forward measurement. The USB hardware test remained excluded while the
driver owned the port. Offline replay and tests competed with the live
estimator after recording ended. The drop counter increased during that
load. The saved recording preceded these jobs, and no new online work
was added to the Pi pipeline.
