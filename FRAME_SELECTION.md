# Indoor15 frame selection and worker backlog

The reference is [Indoor15](INDOOR15.md) at `525c654`. Keep 640×480, the
15 Hz budget, all available IMU measurements, 80 active tracks and 12 clones.
Only use recordings from the calibrated rig. A checkerboard supplies an
external pose estimate for scoring. It never enters the estimator as a pose.

## 1 · Trace the effect of missing images

The native 15 FPS recording contained 824 camera stamps between the first
and last recorded odometry stamps. Eighteen had no corresponding pose.
During the largest gap the recorder had seen five intervening CameraInfo
messages before receiving the earlier bounding pose. IMU acquisition gaps
peaked at 11.1 ms. Host delay and queue expiry can explain missing output.
The original log does not isolate OS scheduling, thermal throttling, Python
execution or DDS as the cause of every stall.

Cold-start the same bag twice with 250 ms image warmup. In the second pass
let the pacer see all frames, then omit camera stamps missing from recorded
odometry inside its span. Keep the identical IMU stream. Compare 746 common
board timestamps with one rigid initial alignment and no scale fit.

| Sequential control | Position RMS | End error | Attitude RMS | Sparse points |
|---|---:|---:|---:|---:|
| Available images | 4.77 cm | 5.09 cm | 3.25° | 370 |
| Observed missing-stamp mask | 6.46 cm | 8.14 cm | 2.97° | 342 |

The mask is a proxy. Pose absence alone cannot identify the discard stage.
Only 16 initialized outputs disappeared, since some omissions predate startup.
Both trials initialized at the same stamp with the same bias. This isolates
an effect of omitted images on position even without a scheduling delay.

## 2 · Shorten expensive bursts

The filter used a Python loop per observation to build the DLT system and
another for projection and Jacobians. The display mapper built the same kind
of matrix separately with corrected camera poses. Keep both pose sets.
Batch the small projections and Jacobians within each track, share the DLT
matrix builder and compute the reduced SVD. The right singular vectors
needed for homogeneous triangulation are preserved. Arrays scale with at
most the clone window per track. Feature and queue limits are unchanged.

With the original pacing and identical inputs, three full replays (native
15, earlier sideways and forward-return) made identical feature gate
decisions and kept identical map timestamps. Maximum absolute state entry
difference was 3.14 × 10⁻⁹. The native clip's 99th percentile CPU time
inside frame processing went from 39.63 to 24.76 ms in one instrumented
pair, excluding IMU advance and image conversion. The total replay CPU
time went from 8.31 to 8.93 s. Frequency and throttling varied, so this
pair supports no claim of a whole-system speedup. The target is shorter
bursts without sacrificing constraints.
