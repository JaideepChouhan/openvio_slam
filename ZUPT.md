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
