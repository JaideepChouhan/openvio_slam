# MSCKF visual update and consistency experiments

This study continues the [timing experiments](../02-timing/synchronization.md) at commit 3524089. The first and repeat hand rotations were recorded at 640×480 with roughly 14 camera frames and 100 IMU samples per second. Raw data stays local. The earlier timing study already examined both recordings. They are regression cases, with no external trajectory reference.

## 1. Reproduce the two large updates

I added a diagnostic to [benchmark_vio.py](../../../tools/benchmark_vio.py). For each batch, stack all tracks that pass their individual gates. Compute normalized innovation squared (NIS) as `rᵀ (H P Hᵀ + R)⁻¹ r` using the prior covariance and all rows before QR compression. The observer measures the actual rotation and position changes across the visual update. Five replays exactly reproduced the stored state and covariance traces. Leave tracing off when measuring CPU time.

| Repeat, shift −47 ms | Identity at 26.599 s | Fitted orientation at 31.156 s |
|---|---:|---:|
| Raw image stamp in ns | 1797772892521801513 | 1797772897078201660 |
| Individual tracks passing | 4 of 5 | 11 of 22 |
| Joint NIS / 95% limit | 119.41 / 79.08 | 79.16 / 243.73 |
| Residual dimensions | 60 | 209 |
| Attitude change | 6.57° | 8.93° |
| Position change | 0.021 m | 0.163 m |
| Endpoints of passing tracks, span in px | 25 × 55 | 42 × 28 |

The first set of observations conflicts when judged together. The second passes a conventional upper-tail check. These thresholds assume the linearized model and independent measurement noise. Selection by a prior gate and correlated tracks change the distribution. The pass rate alone cannot establish statistical consistency.

I saved the priors and observations immediately before both corrections. At the second frame, leaving out each track in turn still gave 8.28° to 10.06°. The IMU and the oldest and newest camera clones moved by 8.92°, 9.04° and 8.90° respectively around world Z. Much of the jump is a shared retrospective heading correction. Absolute yaw has no direct visual reference here. The update changed the estimated Z gyro bias by −0.0055 rad/s, with prior standard deviation 0.0059 rad/s. In a covariance sensitivity test, conditioning that frozen prior on a hypothetical independent gyro bias measurement with zero innovation and standard deviation 0.003 rad/s reduced the correction to 2.49°. This test motivates checking how startup uncertainty enters the filter. No hypothetical measurement is used in deployment.

### Fix the measurement coordinates

The node remaps the whole image before ORB and KLT. The feature manager then applied inverse lens distortion to each rectified pixel again. With the recorded intrinsics, a grid sampled every eight pixels showed a median 1.36 px and P95 13.73 px coordinate change. This is a grid check, independent of where features actually occur. Median changes for the accepted observations at the two frames were 0.95 and 0.30 px.

Use the inverse intrinsic matrix directly on rectified pixels. Keep raw-pixel conversion available for callers with distorted data. Convert residuals and the pose and landmark Jacobians to pixels with the two focal lengths **before** null-space projection. This makes a common pixel variance valid even when fx and fy differ. The previous code used fx for both axes. Tests check both pixel paths and compare projected information to independent numerical differentiation with landmark elimination.

| Run | Rotation RMS, before → after | Largest visual attitude change, before → after |
|---|---:|---:|
| First, default | 1.100° → 1.100° | 2.31° → 2.17° |
| First, fitted and −47 ms | 1.004° → 1.003° | 3.88° → 4.19° |
| Repeat, default | 0.653° → 0.649° | 8.71° → 8.85° |
| Repeat, identity and −47 ms | 0.664° → 0.610° | 6.57° → 7.10° |
| Repeat, fitted and −47 ms | 0.692° → 0.717° | 8.93° → 10.78° |

Rotation RMS compares consecutive VIO attitudes with [tracked bearing rotation](../../../tools/diagnostics/rotation_report.py) using the first fitted mount for scoring. Each row compares matching image pairs for that setting across revisions. Section 8 of the timing report intersected pairs across settings, hence small rounding differences. The original 31.156 s event fell to 1.83° in full replay but a larger event appeared elsewhere. The coordinate error was real and insufficient to explain the jumps. Synthetic position RMSE changed from 33.685 to 33.657 mm with 180/192 individual tracks passing. All 64 software tests passed.

## 2. Propagate startup gyro calibration uncertainty

The estimator was averaging gyro measurements during the stationary start and assigning the mean to the nominal state. It left the bias covariance at the constructor's uncalibrated value of 0.01² (rad/s)² per axis. Integrated bias error couples to heading over time. A large cross-covariance then lets a short relative-motion constraint change the accumulated heading substantially. At the 31.156 s example the prior local Z attitude standard deviation was already 9.14°.

Use the actual duration T for the gyro mean, weighting each sample by its interval. With independent white angular-rate noise density σg, gyro bias random walk σb and elapsed time L since finishing the average, initialize each bias variance as

```text
σg² / T + σb² (T / 3 + L)
```

The first term follows by integrating white noise over T and dividing the integral by T. For the difference between the final random-walk value and its own mean, an increment at time t has weight t/T. Integrating the squared weight gives T/3. Independent drift during L adds σb² L. With 3 s at rest and the configured densities this is about 0.00289 rad/s standard deviation. A seeded simulation of 5,000 noisy stationary windows checks the model against empirical variance. It does not calibrate the physical sensor's noise densities.

A gyro magnitude above 0.05 rad/s now restarts the stationary window, even if a steady turn leaves the accelerometer magnitude constant. This threshold is configurable as `init.static_max_rate`. Hold the rig still through initialization. Slow motion below the threshold, temperature drift, vibration and correlated noise can bias this model. This change leaves the existing metric scale fallback in place.

| Run | Rotation RMS ° per pair | Largest attitude change ° | Batches over 95% limit / applied |
|---|---:|---:|---:|
| First, default | 1.184 | 11.71 | 2 / 20 |
| First, fitted and −47 ms | 0.943 | 1.08 | 0 / 18 |
| Repeat, default | 0.708 | 10.02 | 4 / 36 |
| Repeat, identity and −47 ms | 0.543 | 4.92 | 3 / 18 |
| Repeat, fitted and −47 ms | 0.487 | 2.76 | 1 / 24 |

In the fitted repeat, the 31.156 s event fell to 0.29°, and maximum gyro-bias deviation from startup fell from 0.01088 to 0.00375 rad/s compared to section 1. The identity and −47 ms event at 26.599 s still had NIS 105.50 against a limit of 61.66. Both default runs regressed in rotation RMS. Bias calibration cannot compensate for the current identity mount or make incompatible feature sets agree. All 66 software tests passed.

## 3. Test joint innovations before correction

The largest default jumps in section 2 came from contradictory batches. The first recording had a joint NIS of 4,171 against a limit of 426. The repeat reached 230 against 58. Each track had passed its own evaluation using the same prior. Stacking tracks adds off-diagonal innovation covariance blocks `H_i P H_jᵀ`. Tracks can each be plausible in isolation while requiring incompatible changes to the shared poses.

The [visual update](../../../openvio_slam/estimator/msckf.py) now honors the configured chi-square confidence for individual and joint tests, checks landmark rank before eliminating three dimensions, and rejects a failed batch before changing state or covariance. The live diagnostics distinguish tracks fused from batches rejected. The benchmark's historical `accepted` field counts tracks passing the first test. Use `fused_tracks` for the number actually used.

For a tall measurement matrix with n columns, compute QR on the augmented matrix `[H r]`. The upper n rows contain the compressed measurement and residual. The final diagonal element squared, divided by pixel variance, gives the remaining innovation energy. Those directions have no Kalman gain but still contribute to the statistical test. Use the original residual dimension for the threshold. One linear solve supplies the gain and compressed innovation statistic. A single invalid batch is skipped as a unit, which can also discard good tracks. There is no hard cap on correction size.

| Run | Rotation RMS ° per pair | Largest change ° | Rejected batches / proposed | Fused tracks |
|---|---:|---:|---:|---:|
| First, default | 1.094 | 6.01 | 1 / 22 | 53 |
| First, fitted and −47 ms | 0.943 | 1.08 | 0 / 18 | 50 |
| Repeat, default | 0.564 | 3.90 | 6 / 28 | 67 |
| Repeat, identity and −47 ms | 0.468 | 2.20 | 1 / 16 | 64 |
| Repeat, fitted and −47 ms | 0.491 | 2.96 | 1 / 25 | 114 |

The independent dense calculation matched **109/109** decisions. In the identity −47 ms run, the earlier rejection changed subsequent track selection. The 26.599 s batch no longer reached the joint gate. The 31.156 s update with fitted mounting was 0.28°. Synthetic RMSE remained 33.657 mm. Tests cover contradictory residuals, unchanged state on rejection, full versus compressed updates, QR tail energy, degrees of freedom and configurable confidence. All 70 software tests passed.

## 4. Use consistent right errors during propagation and reset

The covariance described perturbations around the old nominal rotations after the filter had already injected a correction. For a right error, after applying d the new local error is `Log(Exp(−d) Exp(d + e))`. Its derivative with respect to e at zero is the SO(3) right Jacobian Jᵣ(d). Apply this block on both sides of the Joseph posterior, for the IMU and every camera clone, including cross-covariances. This applies to the visual, zero-velocity and optional planar correction paths. Position, velocity and bias errors remain additive.

The old transition used a first-order approximation even though the nominal state used an exponential rotation and a quadratic position step. Differentiate that discrete step directly. For angular increment u, the local orientation block is `Exp(u)ᵀ` and the gyro-bias block is `−dt Jᵣ(u)`. The position derivatives for attitude and accelerometer bias are half a timestep times the corresponding velocity derivatives. Integrated white acceleration noise contributes variance `σa² dt³ / 3` in position and cross-covariance `σa² dt² / 2` between position and velocity. The remaining driving noise still uses first-order discretization.

Numerical central differences check all 15 transition columns and full posterior transport with three camera clones and dense cross-covariances. Other tests compare the specialized velocity update with a dense Joseph update, and check the acceleration noise blocks. All 73 software tests passed.

### Cumulative results against 3524089

| Run | Pairs | RMS ° before → after | P95 ° before → after | Largest visual change ° before → after | Peak position m before → after | Tracks fused after |
|---|---:|---:|---:|---:|---:|---:|
| First, default | 828 | 1.100 → 1.094 | 2.207 → 2.202 | 2.31 → 6.14 | 3.280 → 3.244 | 52 |
| First, fitted and −47 ms | 827 | 1.004 → 0.938 | 2.031 → 1.997 | 3.88 → 1.09 | 2.556 → 2.575 | 50 |
| Repeat, default | 833 | 0.653 → 0.576 | 1.279 → 1.229 | 8.71 → 5.92 | 1.236 → 1.122 | 19 |
| Repeat, identity and −47 ms | 834 | 0.664 → 0.469 | 1.270 → 1.196 | 6.57 → 2.19 | 1.516 → 1.228 | 64 |
| Repeat, fitted and −47 ms | 834 | 0.692 → 0.489 | 1.370 → 1.263 | 8.93 → 2.78 | 1.096 → 1.407 | 114 |

All 95 batch decisions matched dense NIS calculations. The final covariance matrices were symmetric and positive semidefinite within 1e−11. The fitted repeat's original 31.156 s correction was 0.27° and 0.040 m. The repeat with default settings fused only 19 tracks after three batch rejections. On the first run, the largest default visual correction and the largest fitted position correction both increased. These results justify keeping the fitted mounting and timing opt-in. Rotation agreement tests share imagery with the estimator. No independent pose reference is available to measure trajectory accuracy or validate state error against the reported covariance on hardware.

The original baseline with its historical +1400 ms offline alignment changed from 2.285 to 2.229 mm peak position magnitude (950 → 948 initialized states). The router stationary control changed from 12.08 to 15.76 mm (1,601 → 1,563 states). The stationary rate check changes the startup boundary. Neither control fused a visual track. The deterministic 12 s synthetic check changed from 33.685 to 34.008 mm position RMSE. These mixed translation results remain a limitation.

## 5. Cost and reproducibility

Resetting a dozen camera blocks one by one added Python work to the stationary velocity update. Compute the right Jacobians together and transform the affected rows and columns in batches. With twelve clones and 300 updates per timing block, the individual implementation measured about 454–554 µs per zero-velocity update and the batched implementation 306–321 µs. The earlier implementation without covariance transport measured about 204 µs. These microbenchmarks isolate correction cost and exclude feature tracking.

For the full 62.94 s repeat, I pinned sequential replay to one logical CPU with one BLAS thread, one OpenCV thread, fitted mounting, −47 ms timing and tracing disabled. Run order was old, new, new, old. The original CPU times were 8.396 and 8.066 s. Updated CPU times were 8.833 and 7.685 s. The means differ by around 0.3%, smaller than the variation between runs. This comparison excludes reading the bag and the live ROS and camera stack.

The [synthetic motion check](../../../tools/diagnostics/check_motion.py) now accepts multiple seeds. For 20 matched 12 s trials (seeds 103–122), pooled position RMSE was 109.97 mm originally and 109.72 mm afterward. The median trial moved from 85.44 to 85.87 mm. Thirteen trials improved and seven worsened. Both variants passed 3,600 of 3,840 tracks individually. These trials use known trajectories and injected measurement noise. They bypass the phone, tracking and startup. This is a regression test with no clear translation gain.

### Replay instructions

Source ROS 2 and the workspace. Follow [the mount preparation and timing steps](../02-timing/synchronization.md#reproduce-the-comparison) to set FIRST, REPEAT and create the temporary fitted YAML and JSON. Use a clean directory for each revision and setting. For a comparison with the baseline, run the same benchmark from a separate checkout of 3524089. The original replay has no joint diagnostic. Compare one setting at a time with the same original image stamps. The identity setting omits the YAML override. The default also omits the time shift.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=87
out=$(mktemp -d)
python3 tools/benchmark_vio.py "$REPEAT" "$out/fitted.npz" \
  --warmup-ms 250 --camera-shift-ms -47 --extrinsic-yaml /tmp/turn_mount.yaml \
  --trace-updates > "$out/fitted.log"
python3 tools/diagnostics/rotation_report.py "$REPEAT" /tmp/turn_fit.json "$out/fitted.npz"
python3 tools/benchmark_vio.py "$FIRST" "$out/default.npz" --warmup-ms 250
python3 tools/benchmark_vio.py "$LEGACY" "$out/legacy.npz" --camera-shift-ms 1400
python3 tools/benchmark_vio.py "$STATIONARY" "$out/stationary.npz"
python3 tools/diagnostics/check_motion.py "$out/trials.npz" --trials 20
```

LEGACY denotes the old unsynchronized 093621 recording and STATIONARY denotes the 184332 router control. The +1400 ms workaround belongs only to the legacy recording. Use the new check_motion.py by absolute path from either checkout to select the filter version through the working directory. The rotation reporter accepts multiple traces for a shared intersection. Hardware bags and local traces are excluded from these commits.

### Verification and limits

Across all five motion settings and two controls, the batch implementation preserved the original sample stamps and every individual gate decision from section 4. The maximum absolute differences from the scalar reset were 8.13e−9 or less for state elements and 4.66e−11 or less for covariance elements. Small floating point differences can exceed the strict 1e−9 reference comparison on the first default replay.

The ROS package built successfully. An isolated 16 s playback through the installed node with −47 ms and the default mounting received 228 images. All 162 emitted odometry stamps and 162 TF stamps matched image time minus 47 ms. No motor commands or live sensors were used.

Run the 75 software tests from the repository root. The excluded protocol script opens a physical serial port.

```bash
python3 - <<'PY'
import glob
import openvio_slam
import pytest
files = [p for p in glob.glob("tests/**/test_*.py", recursive=True) if p != "tests/hardware/serial_protocol.py"]
raise SystemExit(pytest.main(["-q", *files]))
PY
```

The [consistency tests](../../../tests/unit/test_visual_consistency.py) also check that projected visual constraints leave common global translation and yaw unconstrained at a single linearization. That check is local. It cannot prove long-term observability consistency across changing linearization points. The main remaining risks are the unverified rigid transform, large position corrections on some turns, the existing scale fallback and the lack of an independently measured path. Validate those before enabling a new mounting configuration or claiming metric SLAM accuracy.

## 5. Isolate the attitude drift on the physical rig | 27 December 2026

We froze the first December 26 board fit for the estimator, with the
recorded camera model, zero time shift and a 250 ms warmup. This is the
mount-only experiment in the [rig report](../04-rig/extrinsics.md). To measure
error, convert every state with the same first-fit rotation and ruler arm
(−16, +50, +100) mm. Use every common accepted PnP timestamp per recording
and align with a rigid transform on the first 0.5 s. The board is a camera
reference with its own uncertainty. The camera is also used for tracking.

The offline experiment reused the IMU increments, stationary decisions,
feature observations and camera times from a full replay. Replaying the
unmodified filter on these inputs reproduced every recorded state vector
exactly on all three bags. We next suppressed the feature corrections
alone, then both feature and zero-velocity corrections. The latter measures
integrated gyro attitude after initialization. Its position is unusable.

| Rotation RMS in degrees | Gyro | Gyro + zero velocity | Full e1e189b | Largest accepted visual rotation |
|---|---:|---:|---:|---:|
| Guard, Dec 24 | 2.77 | 2.84 | 6.50 | 2.76 |
| Repeat, Dec 26 | 4.19 | 3.05 | 5.47 | 1.60 |
| Validation, Dec 27 | 5.72 | 4.60 | 27.69 | 10.36 |

### How a large heading correction passed

At 28.498 s after the first initialized validation pose, 34 tracks gave
646 projected residuals. The full innovation statistic was 356.2, below
the 95% threshold of 706.24. The attitude moved 10.36° and gyro bias
changed by 0.00609 rad/s in this one update. The estimated Z bias ended
at −0.01519 rad/s against −0.00131 at startup. Subsequent propagation
subtracts that bias on every step. With visual updates suppressed it
ended at −0.00147 rad/s.

For the six rows of the gain that update attitude and gyro bias, write
B = K[θ,bg] and S = H P Hᵀ + R. The proposed correction d = B r has
predicted covariance C = B S Bᵀ under the linear Gaussian model. Its
squared normalized magnitude dᵀ C⁺ d was 120.47 versus a six-dimensional
99% limit of 16.81. Many small residuals can hide a coherent outlier
in the full upper-tail test. The full NIS arithmetic was correct.
The original decision rule had no check on this concentration of error.
Selection, shared image noise and model mismatch affect these nominal
probabilities. The experiment isolates a filter failure mechanism without
identifying the physical cause of every bad observation.

For full MCAP controls use the same arguments as the mount-only run and
add `--control no-visual` or `--control gyro` to
[benchmark_vio.py](../../../tools/benchmark_vio.py). Keep planar constraints off.
Use `--trace-updates` separately for dense batch statistics, actual rotation
and bias changes. Suppressed batches count as rejected. The controls still
track features and are intended for accuracy comparisons only.

## 6. Limit the inconsistent direction

### Experiments before choosing a gain

All variants below kept the existing per-track and full-batch tests. With
the same first-fit validation input, rejecting the entire batch above the
six-dimensional 99% limit reduced angle RMS from 27.69° to 5.15°, but
position RMS grew from 15.69 to 30.40 cm. Freezing visual gyro-bias gains
gave 8.98° and 17.36 cm. Multiplying the entire gain by the Huber weight
gave 4.71° and 23.79 cm. Those changes affect useful constraints as well.

### Mathematics

Keep the same QR, full NIS, degrees of freedom and tail energy. For a
passing batch, apply the following calculation to the innovation coordinates
already used for the gain. The QR tail has zero gain. Let L = P Hᵀ = K S.
Use the attitude and gyro-bias rows only to find the suspect direction.
Use that direction to modify the gain of **every** correlated state,
including camera clones.

1. Compute C = B L[θ,bg]ᵀ and d = B r. Symmetrize the 6×6 C and retain
   positive eigenvalues above max(10⁻¹⁰ λmax, 10⁻²²). Let k be this rank.
   Skip rank zero. The supported directions may number fewer than six.
2. Compute t = dᵀ C⁺ d in that basis and c = χ²(k, 0.99). Keep the
   original gain if t ≤ c. Otherwise set w = √(c/t).
3. Let u = Bᵀ C⁺ d. Then uᵀ S u = uᵀ r = t. Use
   K′ = K − (1−w) (L u) uᵀ / t. This scales one whitened innovation
   direction. Corrections orthogonal to that direction are preserved.
4. Apply K′ r and use K′ in **both** Joseph covariance terms followed
   by the usual right-error reset. The simplified optimal-gain covariance
   subtraction would be incorrect with K′. The weight depends on the
   observed residual, so this is a robust covariance approximation.

The [filter](../../../openvio_slam/estimator/msckf.py) uses a cached chi-square
threshold. `estimator.attitude_confidence` in [slam.yaml](../../../config/slam.yaml)
defaults to 0.99. Set it to 1 to disable. The visual correction and gyro
bias are linked by the filter. No independent angle clip, fixed bias
or second measurement was introduced.

### Matched results

Each pair below uses the same timestamps. The board counts differ
slightly from the multi-offset comparisons in the rig report because
this comparison uses only zero-shift runs.

| Recording | Poses | Angle RMS before → after | Position RMS before → after | Limited / proposed batches | Tracks fused before → after |
|---|---:|---:|---:|---:|---:|
| Guard | 1,994 | 6.50° → 2.80° | 25.01 → 22.32 cm | 11 / 46 | 740 → 742 |
| Repeat | 1,635 | 5.47° → 5.44° | 10.22 → 10.22 cm | 1 / 21 | 364 → 365 |
| Validation | 1,637 | 27.69° → 4.40° | 15.69 → 11.77 cm | 18 / 38 | 811 → 811 |

On validation, maximum gyro-bias departure from initialization fell from
16.20 to 6.36 mrad/s. The largest single rotation fell from 10.36° to
5.89°. The repeat remains worse in angle than its 3.05° no-visual control.
These bags informed the design. Reserve a new motion run for independent
acceptance. The camera extrinsics and timestamp correction are still
experimental.

### Deployment boundary

Forcing the same weighting on the repository's uncalibrated identity
mount made guard angle RMS grow from about 4.22° to 11.70°. At 99.9%
confidence it grew to 15.80°. A wrong transform changes which innovation
directions the filter interprets as attitude. The ROS loader therefore
preserves legacy behavior for a missing mount or a file explicitly marked
`calibration_info.n_frames_used: 0`. An identity matrix alone is never
used to infer calibration status. User-supplied transforms without that
marker use the configured confidence. Keep a mismatched profile out of
deployment. No experimental rig parameters were installed.

### Verification and Raspberry Pi budget

The full validation MCAP replay matched the cached replay exactly in all
1,694 state vectors for both the directional update and the no-visual
control. With the zero-frame placeholder, a full guard replay reproduced
the original state vectors, decisions, timestamps and final covariance
exactly. The limiter ran on zero batches in that control.

The laptop benchmark captured the 38 passing validation gain inputs.
Eighteen required attenuation. With one BLAS thread, two warmup passes
and 120 timed passes of the helper over all 38 inputs, median process CPU
time was **3.22 ms per 72 s recording** (quartiles 2.98 and 3.64 ms).
That is 85 μs per passing batch, or 1.9 μs per initialized frame averaged
over this recording. The eigendecomposition is always at most 6×6.
The rank-one update uses the existing state-by-measurement cross block.
There is no extra solve in the full innovation space or work on IMU callbacks.

This isolates the helper cost. Changing corrections can also change which
features survive on later frames. The full validation replay consumed
23.46 CPU seconds before and 21.75 after, excluding loading. Thermal
throttling and concurrent processes varied, so this is not a speedup
claim or a Pi measurement. The phone feed was stopped during the study.
The isolated suite passed 136 Python tests and the phone scheduler check.
The hardware protocol test was excluded because the IMU driver held USB.

The new tests cover a coherent outlier among 100 rows, rank deficiency,
an independent whitened SVD calculation, covariance with a modified gain,
a null correction, configuration errors and the placeholder fallback.

### Cross-check with the measured arm and a different time correction

One additional full replay kept the first rotation, the ruler translation
and the repeat-derived −45.7649 ms offset fixed on both sides. Across
1,637 matched board poses, rotation RMS fell from 18.10° to **3.08°**
and P95 from 31.96° to 6.52°. Position RMS increased from **14.82 to
18.26 cm**. Nineteen of 40 proposed batches were limited and 985 tracks
were fused. This comparison uses the same validation motion with different
parameters. It does not qualify the measured-arm profile for deployment.
The next acceptance test should keep both angle and metric position as
criteria on unseen motion. Keep the current rig file unchanged.
