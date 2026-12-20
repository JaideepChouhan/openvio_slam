# MSCKF visual update and consistency experiments

This study continues the [timing experiments](TIMESTAMP_SYNC.md) at commit 3524089. The first and repeat hand rotations were recorded at 640×480 with roughly 14 camera frames and 100 IMU samples per second. Raw data stays local. The earlier timing study already examined both recordings. They are regression cases, with no external trajectory reference.

## 1. Reproduce the two large updates

I added a diagnostic to [benchmark_vio.py](tools/benchmark_vio.py). For each batch, stack all tracks that pass their individual gates. Compute normalized innovation squared (NIS) as `rᵀ (H P Hᵀ + R)⁻¹ r` using the prior covariance and all rows before QR compression. The observer measures the actual rotation and position changes across the visual update. Five replays exactly reproduced the stored state and covariance traces. Leave tracing off when measuring CPU time.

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

Rotation RMS compares consecutive VIO attitudes with [tracked bearing rotation](tools/rotation_report.py) using the first fitted mount for scoring. Each row compares matching image pairs for that setting across revisions. Section 8 of the timing report intersected pairs across settings, hence small rounding differences. The original 31.156 s event fell to 1.83° in full replay but a larger event appeared elsewhere. The coordinate error was real and insufficient to explain the jumps. Synthetic position RMSE changed from 33.685 to 33.657 mm with 180/192 individual tracks passing. All 64 software tests passed.
