# Visual velocity and metric scale

Sections 1–3 describe the initial implementation and development trials.
[Section 4](#4-changing-viewing-distance) covers the current depth model.

## 1. Verify the output frame first

The estimator stores position and velocity in the world frame. Its
rotation R_GI maps IMU vectors to that frame. The ROS Odometry pose
belongs to the header frame (odom), while its twist belongs to the
child frame (base_link). Both publishing paths previously copied the
world velocity directly to the twist. A robot facing world +Y could
therefore move forward while the dashboard read zero forward speed.

Both publishers now send `v_body = R_GI.T @ v_GI`. The launch places
the IMU and base_link at the same origin with the same axes. A displaced
child origin would also need an angular velocity cross lever-arm term.
Pose, internal velocity, camera timing, angular twist fields and filter
covariance are unchanged. Existing consumers that rotated the incorrect
twist themselves must remove that workaround. The dashboard labels the
body X component Forward.

A [ROS message test](tests/test_velocity_frames.py) checks both paths
at +90° yaw. World velocity (0, 2, −0.3) becomes (2, 0, −0.3) m/s.
The package initializer also contained orphaned instance assignments
that raised NameError on import. Removing them allows direct testing
without starting a ROS graph.

## 2. Separate optical motion from metric speed

A normalized image displacement alone cannot distinguish a slow camera
near a wall from a faster camera farther away. This experiment uses the
existing rectified KLT pairs, the measured camera mount, and the IMU clock.
It does not read a board size or a depth map. The checkerboard is used
after replay for scoring. No second detector or extra images are needed.

1. Rotate the new ray back into the old camera frame using integrated
   gyro and the startup bias. Divide by its Z component to get q. For old
   normalized point p and shared starting depth Z, camera translation
   d in units of Z satisfies `p - q = d_xy - q d_z`. Centering eliminates
   the two intercepts. Reject outliers, then refit. Require at least ten
   spread-out inliers and 60% support.
2. Sum the translations in a common inertial frame over a block, divide
   by duration T and call the result u. The IMU velocity averaged over
   this block is `Z u - L`, where `L = (R_end - R_start) p_IC / T`.
   This removes the camera motion caused by rotating the mount.
3. Integrate rotated specific force locally in every block, starting at
   zero velocity. Retain final velocity increment D and displacement
   divided by duration M. For adjacent blocks A and B the camera velocity
   change is `D_A - M_A + M_B + L_B - L_A`, up to gravity times the
   separation of the block midpoints. The unknown starting velocity cancels.
4. Difference two consecutive changes, multiplying the earlier one by
   `(T_B + T_C)/(T_A + T_B)`. This cancels a constant world acceleration
   even with uneven frame spacing. Apply the same operation to changes
   in u to get x, and call the inertial result y. Fit effective depth
   `sum(x·y) / sum(x·x)` over at most 16 informative triples within 15 s.
   Require three triples, normalized change above 0.06/s, positive depth
   between 0.1 and 10 m and cosine agreement of at least 0.8. The cosine
   is a diagnostic, not a probability. Overlapping triples are correlated.

Missing track pairs must interrupt the block. In a retrospective validation
fit at 0.5 s, skipping holes while still integrating the IMU across them
gave cosine agreement 0.26. Discarding incomplete blocks gave 0.96. The
online fit uses only completed blocks. A camera gap above 120 ms clears
scale history and a pipeline reset discards the entire observer.

### First causal trial

The published IMU stream, 0.5 s blocks and an experimental measured mount
gave the following results. Coverage is the fraction of initialized time
with output. RMS is the norm of the velocity error in cm/s over windows
with both board endpoints. Gain is the projection onto reference motion
above 3 cm/s, with 1 ideal. Results describe the emitted subset only.

| Run | Coverage | Matched | MSCKF RMS | Observer RMS | Observer gain |
|---|---:|---:|---:|---:|---:|
| Sideways stops | 69% | 55 | 5.18 | 1.82 | 0.64 |
| Validation | 34% | 39 | 6.73 | 2.08 | 0.69 |
| Repeat | 36% | 47 | 8.25 | 3.24 | 0.39 |
| Guard | 71% | 107 | 5.74 | 1.96 | 0.67 |
| First board run | 24% | 30 | 4.03 | 1.39 | 0.44 |

The stationary recording yielded zero estimates. Across all six replays
the instrumented observer used 7.38 thread CPU seconds per 387 recorded
seconds on the laptop. The filter state and final covariance were
identical with the observer enabled and disabled. The consistent gain
below one motivates testing accelerometer calibration and longer blocks.

## 3. Test scale and direction separately

A fixed accelerometer offset in body axes rotates with the chassis. It
survives the world-frame gravity cancellation. An accelerometer gain error
also distorts the fitted depth. I tested the earlier [independent tilt
calibration](IMU_CALIBRATION.md) on a private copy of each observer input.
An observer-only profile and a global correction cannot be enabled together.

I reused the same recorded tracks, timestamp splits and startup bias to
screen three averaging times. Reconstructing the original trial this way
reproduced every emitted window on the five board runs. The table shows
motion gain, computed on each variant's own available windows.

| Run | Published 0.5 s | Corrected 0.5 s | Corrected 0.6 s | Corrected 0.7 s |
|---|---:|---:|---:|---:|
| Sideways stops | 0.64 | 0.70 | 0.82 | 0.84 |
| Validation | 0.69 | 0.74 | 0.86 | 0.91 |
| Repeat | 0.39 | 0.50 | 0.50 | 0.68 |
| Guard | 0.67 | 0.76 | 0.79 | 0.85 |
| First board run | 0.44 | 0.63 | 0.53 | 0.88 |

The 0.7 s choice improved the gain on all five. Longer windows smooth
both image noise and real motion, change which intervals qualify and
increase latency. The recordings guided this selection, so these are
development results. The first board run also supplied the mount rotation.

### Full replay with the 0.7 s observer

The [scorer](tools/velocity_report.py) uses only exact endpoint matches,
in original image timestamps. For each window it recovers the IMU position
from board pose as `p_WI = -R_WC t_CW - R_WI p_IC`. It divides displacement
by elapsed time, expressing the result in IMU axes at the end. The
baseline is the trapezoidal mean of frame-sampled MSCKF world velocities
over that same window, rotated by its own final attitude. No position
differencing of filter resets, trajectory fitting or rescaling is used.

Motion windows exceed 3 cm/s by the board reference. **Speed ratio** is
RMS estimated speed divided by RMS reference speed on those windows.
**Alignment** is the cosine between the stacked velocity vectors. Their
product is the gain reported above. This distinguishes poor direction
from poor scale. Board pose noise, the shared mount and lens calibration
still affect the reference.

Errors below are vector RMS in cm/s, with MSCKF first and the observer
second. First output is seconds after initialization. Counts are emitted,
matched and moving. Speed ratio and alignment describe the observer.

| Run | Coverage | First output | Counts | All matched | Moving only | Speed ratio | Alignment |
|---|---:|---:|---:|---:|---:|---:|---:|
| Sideways stops | 64.6% | 18.8 | 46 / 37 / 9 | 4.51 → 1.41 | 8.89 → 2.41 | 0.93 | 0.90 |
| Validation | 46.5% | 13.7 | 44 / 38 / 20 | 7.01 → 1.83 | 8.10 → 2.31 | 0.98 | 0.93 |
| Repeat | 59.4% | 14.5 | 57 / 53 / 20 | 7.57 → 2.12 | 7.38 → 2.90 | 0.80 | 0.85 |
| Guard | 68.4% | 11.7 | 79 / 75 / 34 | 5.34 → 1.19 | 7.26 → 1.48 | 0.88 | 0.97 |
| First board run | 29.7% | 11.6 | 27 / 27 / 6 | 3.81 → 1.26 | 3.11 → 1.99 | 1.00 | 0.88 |

Pooling squared errors across the 230 matched windows gives **5.97 →
1.60 cm/s**. On the 89 moving windows alone the result is **7.47 →
2.19 cm/s**. The repeat still underestimates RMS speed by 20%. Across
the five runs, 23 emitted windows lacked a matched endpoint. The sixth
recording, 27.1 s stationary, emitted nothing. It cannot validate speed
accuracy. Both trials exactly reproduced all six baseline timestamp
arrays, feature decisions, state histories and final covariances.

### Computation budget

The observer retains three blocks and 16 scalar fit records. Temporary
workspace grows with the tracked points in one frame. No additional
image buffer, IMU backlog or filter covariance is introduced. Replay
traces are stored only by the offline benchmark.

* In eight alternating passes over 5,479 recorded force and gyro samples
  at a fixed 10 ms step, the median CPU time per observer integration
  fell from 87.6 to 45.6 µs by using OpenCV Rodrigues in place of the
  NumPy exponential. The final rotation and velocity increment agreed
  within 1e-9. This isolates the integration method.
* In the full second trial, thread CPU timers around `integrate` and
  `_observe_velocity` measured 3.01 s for 44,021 inertial steps and
  5.21 s for 8,658 image calls including publication. That totals **8.22
  CPU seconds per 387 recorded seconds**, about 2.12% of one laptop core
  at capture rate. The image call averaged 0.60 ms.
* Total replay process CPU varied from 107.3 to 137.5 s between trials.
  Even the timed observer cost rose from 7.38 to 8.22 s under different
  host loads. These runs do not demonstrate an end-to-end CPU reduction.
  The timers exclude external camera, dashboard and ROS processes.
  Raspberry Pi throughput and thermal behavior remain unmeasured.

### Reproduction and operating limits

Start with the checked-in [slam.yaml](config/slam.yaml), copy it to
`trial.yaml` and set these entries under its existing estimator key.
Leave `imu.accel_calibration` null. This example is specific to the tested
Uno and its 0.9405 publisher gain. Omit the observer profile if the IMU
input is already corrected.

```yaml
visual_velocity: true
visual_velocity_block_s: 0.7
visual_velocity_accel_calibration:
  offset_mps2: [0.1488448930706414, 0.05936365007298588, 0.6914856321148958]
  gain: 1.063264221158958
```

For these bags only, `measured.yaml` contains the [first rotation
fit](RIG_CALIBRATION.md) and ruler measurements, in metres. This is
an experimental reference. Do not replace another rig's calibration.

```yaml
extrinsic:
  R_IC:
    - [0.050964542357131964, -0.045094260598281755, 0.9976818746892329]
    - [-0.9974719049012133, -0.05183409080891874, 0.04861096545798366]
    - [0.04952185734675757, -0.9976370756397874, -0.047621958735654474]
  p_IC: [-0.016, 0.05, 0.1]
```

Use the sourced workspace, a separate ROS domain, and the same bag for
both runs. The normal benchmark configures a single OpenCV thread.
Recordings stay local. Run from the repository root.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=91
python3 tools/calibrate_rig.py extract stops board.npz --square-mm 23
python3 tools/benchmark_vio.py stops base.npz --warmup-ms 250 \
  --extrinsic-yaml measured.yaml --camera-shift-ms -45.764903
python3 tools/benchmark_vio.py stops observer.npz --warmup-ms 250 \
  --extrinsic-yaml measured.yaml --camera-shift-ms -45.764903 \
  --slam-yaml trial.yaml --reference base.npz
python3 tools/velocity_report.py board.npz measured.yaml observer.npz --bag stops
```

With an explicit non-placeholder mount and the observer enabled,
`/openvio/visual_velocity` carries a Vector3Stamped in m/s at the IMU
origin, oriented in base_link axes at the end of the block. The corrected
stamp is the end time. The velocity describes the preceding block,
typically about 0.72 s. A missing estimate produces no message. Never
interpret silence as a stop or hold the last value for control.

The observer remains off by default. It relies on one effective scene
depth and a rigid static scene. Motion at constant velocity alone cannot
initialize scale. A depth change, moving foreground, drift in gyro bias
or weak excitation can invalidate it. Even high coherence can occur with
systematic errors. The MSCKF already consumes these tracks and IMU samples.
Feeding this velocity back as an independent measurement would count
evidence twice.

## 4. Changing viewing distance

The new forward and return test recorded 55 s with 5,480 IMU messages and
1,359 images. All 1,359 showed the board. The board center's camera Z
coordinate started near 57 cm and reached roughly 31 cm. The test used
hand motion. Scoring used measured board poses instead of assuming the
requested travel distance. Replay had zero resets.

**What broke.** Commit `197d928` converted every normalized displacement
using a common effective depth. A point moving toward the camera expands
more in the image for the same metric displacement as the distance shrinks.
The old fit stayed around 54 cm even during a close pass. Every emitted
estimate had coherence above 0.94, yet RMS speed was 22% too high.

**Correction.** Denote depth at the start of frame pair k by Z_k and the
forward component of normalized camera displacement by d_z. For a static
front-facing plane with small inter-frame rotations,
`Z_(k+1) ≈ Z_k (1 − d_z)`. Maintain a scalar ratio `r_k = Z_k / Z_0`
starting at one. Accumulate `r_k d_k` in the inertial frame before
advancing the ratio. The inertial fit now estimates Z_0 in metres.
Report current effective depth as `r_end Z_0`. This avoids mixing
displacements normalized at different distances. The lever correction
remains in metres. The fitted depth is never taken from the board.

A missing pair drops the partial block and breaks the differencing chain.
For a short hole the observer holds its relative depth, so motion in that
hole is unobserved. A time gap above 120 ms or a ratio outside 0.2–5
discards the scale fit and starts a fresh reference. This model can still
fail when turning toward a different surface or tracking mixed depths.

| Same forward-run windows | MSCKF | First observer | Depth correction |
|---|---:|---:|---:|
| Velocity RMS error, cm/s | 7.52 | 2.58 | **0.81** |
| Moving RMS error, cm/s | 8.21 | 2.82 | **0.83** |
| Moving speed ratio | 0.403 | 1.223 | **0.987** |
| Moving alignment | 0.427 | 0.981 | **0.996** |

Both observers emitted the same 24 windows, 20 moving. Initial delay
was 14.1 s and coverage was only **33.7%** of initialized time. The first
pass had no output. The earlier observer was evaluated on unseen data.
The correction was developed using this run, so the corrected result
needs another independent test. Full replay reproduced the original
state history, feature decisions and final covariance exactly.

Replaying the saved tracks and split IMU samples from the five earlier
board runs gave these cross-checks. Validation lost one matched window
and the first run gained two. Each column uses its own available windows.

| Run | Corrected matched | RMS error before → after, cm/s | Corrected speed ratio |
|---|---:|---:|---:|
| Sideways stops | 37 | 1.41 → 1.41 | 0.92 |
| Validation | 37 | 1.83 → 1.81 | 0.95 |
| Repeat | 53 | 2.12 → 2.11 | 0.80 |
| Guard | 75 | 1.19 → 1.13 | 0.94 |
| First board run | 29 | 1.26 → 1.22 | 1.01 |

The correction adds one scalar to persistent storage. In the forward
replay the whole observer took 0.471 CPU seconds in IMU integration and
0.776 in image handling over 54.95 s, about **2.27% of one laptop core**.
The speed ratio on the repeat and the gaps in coverage still preclude
using this as continuous odometry. No online filter feedback was enabled.

## 5. Recover velocity measurements when tracks retire

The baseline here is commit `144806a` with the observer-only calibration
from section 3 and the depth correction from section 4. All latency
numbers below start at the first initialized filter state. They include
waiting for the robot to move. They do not measure ROS startup time.

Feature replenishment checks the active count before the manager retires
tracks at the clone limit. Sometimes a whole group retires at once. In
validation this left 51 frames without a pair, often at intervals of
0.52 s. Resetting a 0.7 s block every 0.52 s starves the observer.

The node now keeps at most 48 endpoint pixels when the active set empties.
It uses the existing previous image and a single additional KLT pass on
the next frame only. Failed matches still interrupt the block. These
points never enter MSCKF or the stop detector. The pass is skipped when
the observer is disabled, the previous image is unavailable, or the gap
exceeds 120 ms. No detector or additional image storage is required.

| Recording | Extra passes | Coverage before → after | First output in s | RMS error in cm/s |
|---|---:|---:|---:|---:|
| Forward return | 8 | 33.7% → 40.8% | 14.11 → 12.83 | 0.81 → 1.17 |
| Validation | 51 | 45.4% → 64.5% | 14.39 → 14.39 | 1.81 → 1.24 |
| Guard | 12 | 68.4% → 77.9% | 11.74 → 7.14 | 1.13 → 1.14 |

Each RMS uses that variant's own matched windows. Coverage alone cannot
guarantee accuracy. In particular the forward result regressed here.
The 71 calls including the observer cost 173 ms of laptop thread CPU in
total. Full replays of these three runs, the first board run and the
stationary clip reproduced the original states, final covariance and
feature decisions exactly. The other two clips had no retirement holes.
