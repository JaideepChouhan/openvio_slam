# Zero-velocity updates and motion detection

## 1. Separate detection errors from trajectory errors

In the [gravity study](IMU_CALIBRATION.md), changing 11 stop decisions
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
python3 tools/zupt_report.py board.npz baseline.npz --bag stops --camera-shift-ms -45.764903
python3 tools/metric_drift.py board.npz measured.yaml baseline.npz --bag stops
```

The [audit](tools/zupt_report.py) matches each physical update to the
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

[The detector](openvio_slam/constraints/zupt.py) now records the motion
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

The [settings](config/slam.yaml) apply to physical IMU samples. Interpolated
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
