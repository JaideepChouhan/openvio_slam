# Zero-velocity updates and motion detection

## 1. Separate detection errors from trajectory errors

In the [gravity study](../05-imu/calibration.md), changing 11 stop decisions
changed validation position RMS by 8.6 cm. On December 27 we added a
55 s side-to-side recording with deliberate stops, motor power disabled
and a stationary checkerboard. We measured the movement from the images
instead of assuming the requested hand movement was exact.

The recording has 5,479 IMU samples, 1,346 images, a maximum IMU gap of
11.1 ms and zero replay resets. Full-resolution extraction found the
8 × 6 inner corners in every image. After pose screening, 1,268 views
remained and 1,178 matched initialized VIO frames. Peak board-derived
lens displacement was approximately 16 cm. Half-resolution detection
left only 915 screened poses. Use full resolution offline.

The baseline checks the variance of angular speed over 20 samples and
the average force magnitude. A steady turn can have zero rate variance.
The filter then checks mean flow below one pixel from at least 15 tracked
points on the preceding image pair. That decision is reused over multiple
IMU updates, including the first instants of motion after a stop.

### Reproduce the audit

Use the measured arm, first-fit rotation and shared shift from section 7
of the gravity study for every run. Leave accelerometer correction and
endpoint force disabled. Use one BLAS and one OpenCV thread and a separate
ROS domain. The checkerboard is used only for offline evaluation.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=91
python3 tools/calibrate_rig.py extract stops board.npz --square-mm 23
python3 tools/benchmark_vio.py stops baseline.npz --warmup-ms 250 \
  --extrinsic-yaml measured.yaml --camera-shift-ms -45.764903 --trace-zupt
python3 tools/diagnostics/zupt_report.py board.npz baseline.npz --bag stops --camera-shift-ms -45.764903
python3 tools/benchmarking/metric_drift.py board.npz measured.yaml baseline.npz --bag stops
```

The [audit](../../../tools/diagnostics/zupt_report.py) matches each physical update to the
median displacement of 48 corners across approximately 200 ms centered
on its timestamp. It excludes missing endpoints. More than 35 px/s is
a motion warning. Less than 4 px/s with angular speed below 0.03 rad/s
is a quiet proxy. The middle is ambiguous. These fixed thresholds compare
640 × 480 captures only. Rotation can move the board image without
translating the IMU. The centered window can span a stop transition.
Treat these as warnings, not definitive labels or independent trials.

### What happens if we just veto turns?

For the cutoff experiment, veto every existing zero-velocity update
above 0.05 rad/s. For the dwell experiment, require ten consecutive
passing physical samples as well. Replay the same feature observations,
recalculating the state, covariance, triangulation and gates. Replaying
the original schedule matched the saved states exactly on all four runs.

| Recording | Baseline updates during visible motion | Cutoff | Cutoff + dwell | Position RMS cm, baseline → cutoff → dwell |
|---|---:|---:|---:|---:|
| Lateral stops | 82 | 20 | 7 | 9.41 → 11.17 → 20.09 |
| Guard | 108 | 18 | 6 | 13.76 → 43.69 → 214.66 |
| Repeat | 114 | 21 | 4 | 8.81 → 20.94 → 318.62 |
| Validation | 70 | 12 | 0 | 18.26 → 29.94 → 387.83 |

On the lateral run the cutoff retained 2,068 of 2,076 quiet samples.
The lower motion count hides a serious regression. Long stretches
without velocity constraints exposed inertial drift and weak visual
scale. Shifting the flow decision to the current image interval alone
gave 12.19 cm on stops and 25.99 cm on validation. Requiring both
adjacent intervals gave 10.45 and 158.32 cm. None of these substitutions
qualified for deployment.

## 2. Separate a confirmed stop from a low-flow velocity prior

[The detector](../../../openvio_slam/constraints/zupt.py) now records the motion
state separately from whether the filter applied a zero-mean velocity
constraint. Low image displacement alone does not establish zero speed.

| State | Meaning | Velocity update |
|---|---|---|
| UNKNOWN | Missing flow, invalid interval or insufficient IMU history | No |
| MOVING | Motion veto or release timer active | No |
| UNCERTAIN | Low flow compatible with a slowdown, insufficient evidence to confirm rest | Yes |
| STATIONARY | Sustained quiet IMU and image evidence | Yes |

UNCERTAIN retains the same 0.05 m/s pseudo-measurement noise as before.
It is still capable of pulling velocity toward zero during real motion.
Do not use the update flag as a standstill signal. For downstream analysis
use `motion_state` from the replay trace or the state in the estimator
log. The detector is not a motor safety interlock.

The [settings](../../../config/slam.yaml) apply to physical IMU samples. Interpolated
camera boundary steps never advance these timers. The first window still
requires 20 physical samples. Within it, maintain the sums of angular speed,
squared angular speed and force magnitude. Test the population variance and
gravity tolerance as before. The rate magnitude and time checks address
the constant-rate blind spot.

- Require 0.20 s of quiet evidence to declare STATIONARY. The gyro limit
  is 0.05 rad/s, the force magnitude must stay within 0.10 m/s² of the
  window mean, and flow must stay at or below half the 1 px threshold.
- On departure from confirmed rest, a rate or force excursion blocks
  corrections for 80 ms, roughly two camera periods on this setup.
  Never accept a speed above 0.50 rad/s or a failed visual or IMU gate.
- A near-constant turn above the quiet rate blocks updates after 80 ms
  within a 0.005 rad/s band around the starting rate. This is wider than
  the measured stationary gyro scatter. Persistent conflicting evidence
  above the quiet rate or half the pixel threshold also blocks corrections
  after 0.20 s of otherwise eligible samples.
- Missing visual support clears the timers. IMU history continues to
  accumulate. After an IMU discontinuity the node constructs a fresh
  detector. A slow translation below the image threshold can still escape
  detection, especially in a distant scene. Pixel displacement depends on
  frame rate. The current tests use the phone's 30 FPS selection.

### Why the two timing checks are separate

During development a longer veto kept a turn blocked until the low-flow
conflict cleared. It changed just 13 more decisions on the lateral capture
with the repository mount, but position RMS grew from 18.60 to 29.12 cm.
A synthetic turn also exposed a case where the variance gate reset the
timer. The final turn timer follows angular speed independently of that
gate. We test steady rotation through a stop transition, noisy rotation
after lost flow, acceleration onset, irregular availability, multiple
physical sample rates, and agreement with direct window statistics.

### Default mount and zero time correction

Full replay from the same bags compares commit `c2641e4` with the
new detector. The default mount is still the repository placeholder.
Use the same measured reference for scoring, whichever mount the filter
uses. A rerun of the commands in section 1 without either camera override
uses this default. Pass zero to the scorer's time shift option in the
stop audit. Preserve the same warmup and initial alignment.

| Capture | Matched views | Position RMS cm | Angle RMS degrees | End error cm |
|---|---:|---:|---:|---:|
| Lateral stops | 1,178 | 23.49 → 18.60 | 4.34 → 2.57 | 38.45 → 31.21 |
| Validation | 1,637 | 26.25 → 26.63 | 7.97 → 8.07 | 27.33 → 27.83 |

On the new run 1,958 of 2,775 corrections were confirmed stops. The
other 817 were uncertain. Of 1,770 samples with visible board motion,
zero were labeled STATIONARY. Corrections during visible motion fell
only from 72 to 70. This distinction matters when interpreting the
improvement. The validation run also had zero confirmed stops in the
motion group, while 66 velocity corrections still passed there.
The lateral capture was used during development. Its 21% position RMS
improvement does not establish general accuracy.

## 3. Transfer and cost checks

Full MCAP replay used the measured arm and −45.764903 ms shift for
both estimators. All comparisons use the same recorded camera intrinsics
and initial rigid alignment, with no scale fitting. The final implementation
is [2b22ebb](https://github.com/JaideepChouhan/openvio_slam/commit/2b22ebb).
For each capture the physical decision stamps in the new trace matched
the IMU headers exactly.

| Capture | Poses | Position RMS cm | Angle RMS degrees | End error cm |
|---|---:|---:|---:|---:|
| Lateral stops | 1,178 | 9.41 → 9.51 | 2.15 → 2.43 | 15.38 → 15.08 |
| Guard | 1,993 | 13.76 → 13.91 | 2.82 → 3.07 | 14.08 → 13.09 |
| Repeat | 1,637 | 8.81 → 8.61 | 6.87 → 6.64 | 6.58 → 5.82 |
| Validation | 1,637 | 18.26 → 18.57 | 3.08 → 3.09 | 26.08 → 26.55 |

| Capture | All updates | Updates above 0.05 rad/s | Updates during visible motion | Confirmed stops during visible motion | Confirmed / quiet proxy samples |
|---|---:|---:|---:|---:|---:|
| Lateral stops | 2,918 → 2,834 | 292 → 259 | 82 → 80 | 0 / 1,775 | 1,849 / 2,076 |
| Guard | 4,068 → 3,902 | 879 → 749 | 108 → 106 | 2 / 3,023 | 2,439 / 2,593 |
| Repeat | 3,312 → 3,002 | 949 → 702 | 114 → 111 | 0 / 2,861 | 1,445 / 1,674 |
| Validation | 3,533 → 3,425 | 214 → 182 | 70 → 64 | 0 / 2,488 | 1,631 / 2,805 |

Counts are physical samples, not independent stop events. The detector
is conservative on validation. Across the four runs, 2 of 10,147
motion-warning samples were called STATIONARY. Corrections during those
windows fell from 374 to 361, a much smaller effect. Position RMS
improved on one of the four measured-mount runs. The unresolved question
is how to estimate velocity during ambiguous low-flow intervals without
relying on repeated zero-mean constraints.

We also replayed the stationary 30 FPS bag using the repository settings.
All 421 saved states matched exactly, including the 9.05 mm peak over
the final 15 seconds. There were no resets across the seven final replays.
The model still needs an independent long straight drive with a measured
stop line and a fixed production camera calibration before use in SLAM.

### Computation on the laptop

Replaced the repeated conversions from deques to arrays and separate
NumPy reductions with an update of three rolling sums and scalar norms.
This costs constant work per sample and retains 20 pairs of scalars.
No extra threads, camera processing, sensor queues or feature reductions
are involved. Recording the per-sample trace is optional and offline only.

On the 5,117 physical steps of the lateral replay, the detector loop
took **204.1 → 25.6 ms** median process CPU time, an 87% reduction.
Warm the window with the preceding 20 samples, take the exact physical
intervals from integer IMU header differences, and reuse the same
tracked flow decisions. Run one warmup and 12 paired passes with alternating
order. Check for 2,918 and 2,834 accepted updates respectively. The
median paired saving was 175 ms, around 0.34% of one core over 51 s.
An earlier timing pass used differences of floating-point seconds.
Two timer-boundary decisions differed. The integer-header version
reproduces the full replay count.

The percentage applies only to the detector. Full replay timing varied
with laptop load and temperature. There is no evidence for an equivalent
whole-pipeline speedup or a measured Raspberry Pi rate. The ROS build,
169 software tests and phone scheduler test passed. The hardware protocol
test was excluded. We kept the camera calibration, IMU profile, controller
firmware and running ROS processes unchanged during the offline comparison.
