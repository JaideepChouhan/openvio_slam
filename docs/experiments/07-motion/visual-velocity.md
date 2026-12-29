# Visual velocity and metric scale

The observer is experimental and disabled by default. See the
[latest replay comparison](#end-to-end-replay-results) and
[operating limits](#reproduction-and-operating-limits). Sections 1–4
record earlier trials. Sections 5–6 update track handling, timing and
scale estimation.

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

A [ROS message test](../../../tests/regression/test_velocity_frames.py) checks both paths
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
calibration](../05-imu/calibration.md) on a private copy of each observer input.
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

The [scorer](../../../tools/diagnostics/velocity_report.py) uses only exact endpoint matches,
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

Start with the checked-in [slam.yaml](../../../config/slam.yaml), copy it to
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
fit](../04-rig/extrinsics.md) and ruler measurements, in metres. This is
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
python3 tools/diagnostics/velocity_report.py board.npz measured.yaml observer.npz --bag stops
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

## 6. Coverage, initialization and scale consistency

### Which gaps should invalidate scale?

Across the six moving recordings there were 11 image intervals above
120 ms with valid endpoint tracks. The longest was about 280 ms. The
120 ms unconditional cutoff cleared useful scale information. This
especially hurt the sideways run, which lost early motion evidence
four times. A separate 1.2 s interruption in the first board recording
had no usable correspondence.

The [observer](../../../openvio_slam/estimator/visual_velocity.py) now uses the
following checks. These limits apply to velocity estimation alone.

* Up to 120 ms, require at least ten inliers. Between 120 and 300 ms,
  require at least twenty inliers from the main tracker. Both require
  at least 60% support and enough spatial spread. A long pair cannot
  use the one-frame retirement fallback.
* The IMU timeline still resets on a physical gap above 50 ms. Cumulative
  propagation must match camera time within 1 µs. A mismatch, reversed
  timestamp, interval above 300 ms or rejected long pair drops the fit.
  A short missing pair still breaks the block. No missing motion is
  synthesized or silently included in the inertial differences.
* Keep the 0.7 s block length, the 16-record limit and the 15 s age
  limit. In these trials a longer expiry increased coverage mainly
  during later quiet periods. It would also allow older scale evidence
  to influence the next movement.

### Estimate magnitude and check direction separately

The earlier least-squares solution was `Z = Σ(x·y) / Σ(x·x)`, where
x measures changes in normalized visual velocity and y measures
corresponding metric inertial changes. The estimate is sensitive to
error in x. Even at fixed magnitudes, directional disagreement
automatically reduces Z. A single constant multiplier cannot correct
that effect on all recordings.

The new estimate is the positive **root energy ratio**
`Z = sqrt(Σ(y·y) / Σ(x·x))`. It treats the two magnitudes symmetrically.
The previous solution equals this estimate times the aggregate cosine.
The change assumes comparable relative errors. Excess accelerometer
noise can inflate the new estimate. This is an empirical model choice,
not an unbiased estimator for arbitrary sensor noise.

Require changes above 0.03/s visually and 0.015 m/s inertially, with
pairwise cosine above 0.75. Two retained changes can start the fit when
aggregate cosine is at least 0.93. From three onward the existing 0.8
threshold applies. Consecutive informative disagreements suspend output
at two and clear the fit at three. Weak changes do not refresh old
evidence. Cosine is computed on retained samples. The gates select
agreeing directions and neighboring triples overlap, so the value should
never be interpreted as an independent confidence probability.

At the default duration, even ideal motion requires four completed
blocks for the first two changes. The earliest result is about 2.8 s
after the first usable pair. Startup at rest supplies no metric scale.
The default MSCKF initialization and ZUPT behavior are unchanged.

### Isolate the effect of scale fitting

I replayed the same saved tracks and split inertial samples, changing
only the regression formula. Both versions emitted exactly the same
windows in every run. The table shows moving RMS speed divided by
reference RMS speed. Values nearer 1 are better.

| Run | Directional least squares | Root energy ratio |
|---|---:|---:|
| Forward return | 0.947 | 0.990 |
| Sideways stops | 0.897 | 0.918 |
| Validation | 0.929 | 0.964 |
| Repeat | 0.820 | 0.854 |
| Guard | 0.945 | 0.975 |
| First board run | 0.992 | 1.020 |

The new formula improved five of the six speed ratios. The first board
run slightly overshot. The repeat still underestimated speed even after
the change. Its direction alignment was only 0.84. Multiplying every
velocity by a fixed gain to force that run to 1 would increase vector
error on that run and distort the other runs.

### End-to-end replay results

The comparison starts from `144806a`. I reconstructed that observer from
the saved normalized KLT tracks and timestamp-split inertial data.
The new observer runs in the ROS node on full bag replay. Both use
the same mount, time correction and accelerometer profile. The board
data enters only the offline scorer. All six motion recordings were used
during development. The clip named Validation is also development data.

The [velocity scorer](../../../tools/diagnostics/velocity_report.py) now reports two kinds
of coverage. Overall coverage sums disjoint output durations divided by
initialized time. **Motion coverage** independently segments the board
reference into disjoint intervals at least 0.7 s long, skipping board
gaps above 120 ms. It selects intervals with mean IMU displacement speed
above 3 cm/s and counts only time shared with actual output windows.
This prevents long periods at rest from dominating the motion measure.
It measures retrospective interval coverage. A consumer receives a
block mean only at its end.

| Run | Overall coverage | Motion coverage | First output after filter initialization, s |
|---|---:|---:|---:|
| Forward return | 33.7% → 77.4% | 61.8% → 90.4% | 14.11 → 6.53 |
| Sideways stops | 64.6% → 91.3% | 51.0% → 97.3% | 18.75 → 5.14 |
| Validation | 45.4% → 79.3% | 75.4% → 94.9% | 14.39 → 4.37 |
| Repeat | 59.4% → 72.9% | 88.3% → 94.1% | 14.47 → 10.14 |
| Guard | 68.4% → 83.1% | 94.9% → 100.0% | 11.74 → 5.08 |
| First board run | 31.8% → 60.5% | 54.9% → 77.1% | 11.58 → 8.69 |
| **Mean across recordings** | **50.6% → 77.4%** | **71.0% → 92.3%** | **14.17 → 6.66** |

Pooling the reference motion seconds instead of giving each recording
equal weight gives 75.5% → 94.4%. These results include no predicted
or backfilled windows.

| Run | Matched windows | Vector RMS, cm/s | Moving RMS, cm/s | Moving speed ratio |
|---|---:|---:|---:|---:|
| Forward return | 24 → 55 | 0.81 → 0.68 | 0.83 → 0.90 | 0.987 → 0.990 |
| Sideways stops | 37 → 55 | 1.41 → 1.30 | 2.41 → 2.18 | 0.922 → 0.918 |
| Validation | 37 → 71 | 1.81 → 1.69 | 2.29 → 2.35 | 0.954 → 0.964 |
| Repeat | 53 → 64 | 2.11 → 2.02 | 2.90 → 2.95 | 0.801 → 0.854 |
| Guard | 75 → 88 | 1.13 → 1.12 | 1.38 → 1.46 | 0.940 → 0.975 |
| First board run | 29 → 55 | 1.22 → 1.03 | 1.97 → 1.88 | 1.009 → 1.020 |

Each version uses its own emitted windows with exact board endpoints.
Pooled vector RMS fell from 1.52 to 1.39 cm/s over 255 and 388 matched
windows. Moving RMS was effectively unchanged at 1.98 cm/s over 108
and 129 moving windows. Four individual runs showed small increases
in moving RMS. The mean absolute deviation of per-run speed ratios
from one decreased from 6.75% to 5.32%. Improvement in overall coverage
does not establish better accuracy on every movement.

To reproduce, use the section 3 commands and the same trial configuration
in both checkouts. Run the latest scorer on both traces. Use the original
image timestamps for endpoint matching. A profile of the camera and IMU
mount for another robot must come from its own calibration.

### Laptop cost and deployment decision

Across all seven full replays, including the stationary clip, observer
thread timers measured 3.56 CPU seconds in 50,397 IMU integration calls
and 6.33 seconds in 9,924 image calls. The latter included any extra
KLT pass and publication. Together this was 9.89 CPU seconds per 441.95
recorded seconds, equivalent to **2.24% of one laptop core** at capture
rate. Image handling averaged 0.64 ms. The observer cost ranged from
1.48% to 2.80% by recording. The timers exclude endpoint selection
after feature retirement, benchmark tracing, the main filter and
external processes. The entire offline replay loop used 159.62 process
CPU seconds. Neither measurement predicts Raspberry Pi throughput.

The retirement buffer retains at most 384 bytes of float32 point
coordinates plus array overhead. The fit history and image buffers
did not grow. No extra camera stream or background worker is required.

The stationary recording produced no metric output. Across all seven
runs the initialized timestamps, state histories, feature decisions
and final covariance matched the observer-disabled baselines exactly.
The ROS build and 189 automated tests passed, excluding the separate
hardware protocol exercise.

Keep the observer opt-in. This experiment improves available measurements
without correcting position drift inside the main filter. The remaining
14.6% speed shortfall on Repeat and dependence on one dominant scene
surface warrant an independent test with multiple depths. Before any
fusion, account for shared IMU samples and visual tracks.
