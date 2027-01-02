# Indoor15 · first bounded VIO and sparse map benchmark

This is the original benchmark at `525c654`. See the
[frame selection and queue follow-up](../../experiments/09-frames/selection.md) for the revised
sampling schedule, recovery budget and measured trade-offs.

**Decision — hold at 15 FPS.** The laptop can process the recorded frames within a
66.7 ms period. Position and depth still miss the proposed accuracy targets.
More points would currently give a denser picture of an inaccurate scene.

The [measured room test](room-stops.md) reached 14.07 Hz with a pose for
every in-span image. Metric tracking expired after one forward move.
The [view recovery replay](recovery.md) reduced the final return error from
44.23 to 1.06 cm on the same recording. The sparse map remained empty.
The [camera pose and triangulation replay](triangulation.md) recovered
56 display points with unchanged odometry. Forward board depth still
misses the target, and room landmark depths remain unverified.
The [checkerboard pose experiment](geometry.md) tests whether the tracked
pixels support better depth and measures the effect of revising recent points.
The [sideways scale experiment](sideways.md) reduced pooled revised depth
p90 from 13.18% to 8.50% across six board replays. The short December 29
clips still miss pose targets. The distance sweep remains open.

The [spatial feature benchmark](spatial.md) fills unused slots with
map-only tracks. Indoor15 now counts primary and supplemental tracks
together against the same 80-track ceiling.
The [low-contrast follow-up](texture.md) uses local intensity changes
to rank spare tracks. Use `map.spatial_ranking: grid` for the original
spatial selection control.

The [heading and stop experiment](heading-and-stops.md) separates local
`/odom` from corrected `/openvio/map_odom`. Set `estimator.align_heading`
and `constraints.confirm_stops` to false to reproduce the previous profile.
Heading registration requires `position_anchor`. Stop confirmation requires
`rest_bias_s`. Keep both options off for the older comparisons below.

The current opt-in configuration also tests a [visual attitude reference](../../experiments/10-heading/orientation.md).
It assumes a nearly frontal scene that the camera revisits. The
[position correction](../../experiments/08-scale/position.md) reuses this view
when two metric checks agree. Disable `estimator.view_recovery` to reproduce
the original room test. Also set `estimator.position_anchor` to `false`
to keep only the attitude correction.
Disable both `position_anchor` and `attitude_anchor` for the earlier output.

## Operating limits

Use [indoor15.yaml](../../../config/indoor15.yaml) with the
[measured Uno and phone mount](../../../config/uno_phone_rig.yaml). This is an opt-in
experiment. The regular launch keeps its existing profile. These limits separate
how much work to do, what geometry to keep, and how to judge the result.

| Component | First profile | Enforcement or test condition |
|---|---|---|
| Camera | Rear lens, landscape 640×480 BGR8 after JPEG decoding, phone selector 15 FPS | Calibrated raster and stride checked before queueing. Keep the same lens, crop, mount and zoom. |
| Camera work | 15 Hz over time, quarter-period early tolerance | Source timestamps gate entry into VIO before IMU integration. No accumulated credit after stalls. The relay and JPEG decoder still pay for all transmitted frames. |
| IMU | 100 Hz, Uno acceleration multiplier 0.9405, camera offset −45.764903 ms | Keep every IMU sample. Offset is added once to the image time. Recalibrate if the rig changes. |
| Features | ORB target 80, FAST 25, pyramid 8 levels × 1.2, 4×5 grid, refill below 50 | Cap **all active tracks** at 80 after retirement and refill. A detector target alone cannot bound survivors plus new tracks. |
| Estimator | 12 camera clones, minimum 3 observations for lost tracks, pixel noise 0.5 px | MSCKF and ZUPT remain enabled. Visual velocity is diagnostic only. Its acceleration correction is local to the observer. |
| Startup and stops | 3 s quiet IMU, then visual stillness check over ≥0.5 s, 15 matched features minimum, 1 px flow threshold | Start on a support facing a fixed textured scene. Stop dwell 0.20 s, release 0.08 s. Planar constraint disabled. |
| Sparse display map | 4 or more surviving views, first-to-last parallax ≥2°, estimated camera Z from 0.35 to 1.50 m and reprojection error ≤3 px in **each** view | Check the two focal lengths separately. Admission does not gate MSCKF features or remove old points as the camera moves. |
| Storage and publication | 8,000 XYZ float32 entries (96,000 bytes for coordinates), 2 Hz cloud when populated, 500 poses of history, dashboard camera limit 10 FPS | Ring buffer overwrites oldest entries. Counts include repeated observations of the same surface. No persistent landmarks, occupancy voxels or loop closure yet. |
| Transport and CPU | IMU subscriber depth 100, timeline capacity 300, worker queue 6 frames with 180 ms burst allowance, default 1.5 s maximum coast, 1 OpenCV and 1 BLAS thread | Existing queue and thread settings. Count source pacing, queue loss and synchronization failures separately. |
| Test conditions | Static textured background, steady illumination, slow manual translation about 3–5 cm/s with pauses, initial target near 0.55–0.60 m | Proposed test conditions. Neither speed nor scene distance can be guaranteed by the monocular detector. |

A single image supplies a bearing. A far textured object may help orientation
without providing accurate depth. For a centered point and lateral translation,
a 2° bearing change needs about `Z × tan(2°)` of baseline. That is 17 mm at
0.5 m, 35 mm at 1 m and 52 mm at 1.5 m. Even a full 12-frame track spans only
about 0.73 s at 15 FPS. At 3 cm/s it travels about 22 mm. Forward motion gives
less parallax near the image center. This is why the first range test starts
near 0.6 m. **No reliable maximum mapping distance has been demonstrated.**

The bounded triangulator checks the three constrained singular directions of
the homogeneous DLT system. An exact solution has a fourth singular value near
zero. Rejecting it for that reason discarded perfect geometry. The original
unbounded mode is retained for comparison. Good conditioning and low reprojection
error still permit a common scale error in both camera translation and depth.

## Recorded results

Intel i7-8650U laptop, ROS 2 Jazzy, December 27–28, 2026. Same four local
recordings, 250 ms replay warmup, full IMU stream. Each trace was replayed
again from a clean snapshot of the staged code. Saved trajectories, decisions,
covariance, feature counts and map observations matched exactly. Times below
are from the second run. CPU is process seconds divided by recording duration,
with 100% equal to one logical core. These are sequential estimator costs,
excluding bag loading, phone, transport and dashboard.

| Input | Seconds | Processed Hz after init | Paced out | Active median / max | Image p95 ms | CPU | Map admissions |
|---|---:|---:|---:|---:|---:|---:|---:|
| Sideways, board and keyboard | 55.0 | 14.92 | 536 | 66 / 79 | 27.27 | 14.1% | 305 |
| Forward and back, board | 55.0 | 14.94 | 533 | 66 / 80 | 17.41 | 13.4% | 55 |
| Room without board | 65.0 | 14.25 | 0 | 80 / 80 | 15.29 | 12.6% | 112 |
| Stationary | 27.1 | 15.01 | 261 | 61 / 73 | 14.95 | 9.5% | 0 |

All four had zero estimator resets. Two sideways and one forward frame lacked
a right IMU bracket in the sequential replay. At least 98% of initialized
samples had 15 or more active tracks in each clip. Active counts include new
detections. The room had no measured displacement. The still clip reached
2.06 cm peak IMU position magnitude despite producing no points.

### Metric checks

The 8×6 inner-corner checkerboard has measured 23 mm squares. Solve PnP on raw
images and compare camera poses at identical source timestamps with a single
initial rigid alignment and measured lever arm. Never fit a scale. For depth,
intersect each admitted feature's first surviving rectified ray with that
frame's PnP plane. Score only intersections inside the inner corner rectangle.
The estimates share images and camera calibration with the reference. This
is a consistency check, with correlated samples and possible board texture
used by VIO, not independent motion capture.

| Recording | Camera position RMS / final error | Attitude RMS | Scored points | Reference Z | Median / p90 absolute depth error |
|---|---:|---:|---:|---:|---:|
| Sideways | 4.04 / 4.87 cm | 1.20° | 100 of 305 | 0.563–0.597 m | 28.67% / 31.95% |
| Forward and back | 29.38 / 37.11 cm | 7.26° | 17 of 55 | 0.527–0.564 m | 3.64% / 12.45% |

The sideways median estimated/reference depth ratio was 0.713. The forward
sample is too small to declare its distance band better. Motion direction,
pose quality and feature survival all changed. A distance sweep must keep
those fixed. The separate velocity observer covered 94.3% and 84.4% of moving
time with moving vector RMS errors of 1.80 and 0.92 cm/s respectively. The
corresponding filter errors were 4.22 and 9.74 cm/s. The observer does not
correct the pose used for triangulation. Investigate that disagreement at
fixed load before increasing detail.

### Timed transport replay and sensitivity to the first frames

A separate isolated ROS domain replayed the sideways recording at wall-clock
speed. Preserve recorded receipt intervals and shift both sensor clocks equally.
Send 825 paced JPEGs through the loopback TLS phone relay, rosbridge and camera
bridge. Publish all 5,479 recorded IMU messages through ROS. Use one read-only
dashboard client. No serial reader, live Wi-Fi or phone encoder in this test.
The IMU was replayed directly, and simulator and client CPU are excluded.
The 46 s steady sample gave 15.01 Hz odometry, median/p95 header age
120/185 ms, 92.37% mean CPU, 122.90% p95 and 311 MiB proportional memory.
There was one missing left bracket at startup, no queue drops and no resets.
The run emitted 765 poses and 85 cloud messages, reaching 512 points.

The ordinary sequential test uses decoded images from the bag. The transport
test selects compressed frames upstream, has a different startup and waits
for a right IMU bracket. To isolate one variable, repeat the sequential test
changing **only** the initial image exclusion interval. The underlying IMU
stream, recording and estimator settings remain fixed.

| Sideways run | Camera position RMS | Attitude RMS | Map count |
|---|---:|---:|---:|
| Sequential, 0 ms | 8.93 cm | 4.78° | 334 |
| Sequential, 125 ms | 11.91 cm | 2.26° | 507 |
| Sequential, 250 ms | 4.07 cm | 1.22° | 305 |
| Timed transport | 4.10 cm | 7.48° | 512 |

For this comparison only, the different selected images leave insufficient
common endpoint coverage for exact matching. Use 1,247 shared board times
over 50.95 s, linear position interpolation and quaternion SLERP, excluding
intervals longer than 120 ms in any run. No extrapolation. This demonstrates
sensitivity to which frames enter tracking and initialization. It does not
establish the cause of the timed run's larger rotation error. Keep all three
start conditions in the regression set.

## First live 15 FPS run · December 28

**Result — throughput met the short-run target. Latency, continuity, position
and depth need work.** Same Uno, same mounted phone set to 15 FPS, motor power
off, fixed 23 mm checkerboard, laptop on AC. Three hand-guided lateral returns.
The capture includes 7 seconds of pre-trigger data and 48 seconds after motion.
All 825 recorded raw frames yielded all 48 corners. The requested 6 cm motion
was guidance only. All camera position errors below use the observed board.

| Recorded stream | Samples | Rate from headers | Largest header gap |
|---|---:|---:|---:|
| IMU | 5,480 | 99.62 Hz | 11.1 ms |
| Compressed camera and CameraInfo, each | 826 | 15.01 Hz | 97.5 ms |
| Odometry | 806 | 14.67 Hz | 407.8 ms |

The VIO node initialized once. No reset or new sync rejection occurred during
the clip. Within the odometry span, 18 of 824 camera stamps lacked a pose
(2.18%). The worker drop counter rose from 6 to 23 between nearby log samples.
The pacer counter stayed at zero. Counter sampling times and bag endpoints
differ. The startup log also showed one lag rejection and four missing left
brackets before the motion recording.

Five camera stamps were inside the largest odometry gap. The recorded camera
metadata for those five was already available before the earlier bounding pose
reached the recorder. That pose arrived about 623 ms after its original
camera stamp. The largest IMU **arrival** gap was 119 ms despite regular
source stamps. These observations implicate host buffering or processing.
They do not isolate a thread, CPU throttling or middleware as the sole cause.
Use header spans and counts to measure FPS. The camera bridge's short-term
display sometimes exceeded 30 FPS even when the source was at 15.

| Pipeline processes | Stationary, 30 s | Motion and settling, 40 s |
|---|---:|---:|
| VIO | 67.53% | 60.85% |
| Dashboard server | 48.16% | 41.72% |
| Serial IMU publisher | 25.63% | 21.87% |
| Camera bridge | 10.47% | 9.45% |
| rosbridge | 6.87% | 5.67% |
| Phone relay | 2.60% | 2.17% |
| Static TF | 0.33% | 0.20% |
| **Mean / p95 CPU** | **161.59 / 194.82%** | **141.94 / 179.43%** |
| **End PSS** | **371.26 MiB** | **370.86 MiB** |
| Odometry Hz | 14.79 | 14.61 |
| Header age median / p95 | 133 / 295 ms | 130 / 334 ms |

CPU percentages use one logical core as 100%, sampled every two seconds.
Age starts at the corrected pose header, including the 45.765 ms correction.
The stationary window used a read-only dashboard connection with a second
client joining toward the end. The motion window used the existing connection.
Recording was active during motion. The table excludes the profiler, recorder,
browser rendering, phone and other laptop programs. Their load can still
affect scheduling. These windows cannot establish a CPU saving from motion.
This was a laptop benchmark, with no Pi measurements yet.

**Online pose versus cold replay.** On all 806 live poses the camera position
RMS was 6.48 cm, final error 6.59 cm and attitude RMS 1.36°. For the comparison
below, restrict both runs to the same 745 board timestamps over 51.21 s.

| Path | Position RMS | Final error | Attitude RMS | Sparse points at end of run |
|---|---:|---:|---:|---:|
| Live, initialized before recording | 6.68 cm | 6.60 cm | 1.38° | 265 |
| Cold sequential replay | 4.77 cm | 5.09 cm | 3.25° | 370 |

The point totals cover each full run. The live log provides counts only.
The replay retained 80 tracks at peak, processed images in 39.56 ms p95,
paced out seven frames and missed one right bracket. Of 370 map admissions,
137 had first rays inside the inner board rectangle at reference Z of
0.558–0.600 m. Median absolute relative depth error was **24.14%**, p90
**34.27%**. The median estimated/reference ratio was 0.759. This repeats the
earlier lateral underestimation near 0.6 m. The velocity observer covered
99.4% of moving time, with 2.29 cm/s moving vector RMS error versus 5.01 cm/s
for the filter. These depth and velocity measurements are offline only.

The first follow-up should replay the same selected frames and initial state
with and without the observed queue losses. This separates sensitivity to frame
selection from scheduling cost before making another estimator change.

## Proposed acceptance tests and order of work

These thresholds are engineering targets for this project. They are not
derived sensor specifications. Treat missing evidence as unverified.

1. **Keep the current load fixed.** Check timestamps over at least 60 s after
   initialization. Require camera and odometry 14–15.5 Hz, IMU 98–102 Hz,
   no IMU stamp gap over 50 ms, no reset, under 1% queue loss, odometry
   header age p95 ≤250 ms, and offline processing p95 ≤50 ms per image.
   Require at least 15 active features on 95% of initialized frames and
   no map growth while stationary. These are separate from pose accuracy.
2. **Stabilize pose and scale.** Compare the same traces at all three start
   offsets. Audit when velocity, orientation and depth first separate from the
   reference. Check lateral and forward motion, plus a still hold. Require
   camera position RMS ≤3 cm, final displacement error ≤3 cm and attitude
   RMS ≤2° on each moving run. Include a scene with the target masked from
   tracking to check dependence on the board.
3. **Measure distance independently.** At 0.45, 0.60, 0.75, 1.0 and 1.5 m
   repeat the same lateral baseline, speed, lighting and texture. Record
   per-distance coverage, admitted count and error, including empty trials.
   Require ≥30 scored points on each of three separate passes per band,
   median absolute relative depth error ≤10% and p90 ≤20%. Count each
   pass separately. Confirm in an ordinary room with measured landmarks.
   Publish only the contiguous range that passed. Test a longer baseline
   separately if distant tracks lack parallax.
4. **Verify on the Pi 5.** Run the same rig and one dashboard client for
   15 minutes. Log clock, temperature, memory, drops and latency. Start with
   a budget of two cores on average, p95 below three cores, 512 MiB total
   process PSS, no sustained memory growth or thermal throttling. Laptop
   results cannot validate this budget. If over budget, reduce work before
   increasing map density.
5. **Advance one parameter per experiment.** Keep a frozen 15 FPS reference.
   After the above checks, try 20, 25 and 30 FPS in separate profiles. At
   each step repeat the same tests. Doubling FPS halves the time spanned by
   a fixed clone count. Recheck parallax before considering more clones.
   Change the feature cap or map resolution in separate runs and retain only
   improvements that meet the compute and accuracy targets. Add persistent
   landmarks, bounded voxel fusion, relocalization and loop closure in stages
   with repeat-visit, drift, memory and false-loop tests.

## Reproduction

From the repository root with ROS 2 Jazzy and the built workspace sourced,
use the same mounted rig and set the phone to **15 FPS**. The launch also
requires the workspace's camera bridge and serial hardware. Replace the
address with the host's current Wi-Fi address. Run each command in its own
terminal for the live test.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0
ros2 launch openvio_slam openvio_slam.launch.py \
  slam_yaml:="$PWD/config/indoor15.yaml" rig_yaml:="$PWD/config/uno_phone_rig.yaml"
python3 tools/phone_relay.py "$WIFI_IP" --rig-yaml config/uno_phone_rig.yaml
python3 tools/benchmarking/profile_pipeline.py --seconds 60 --interval 2 --odom
```

Use an isolated domain for offline replay. Supply a local MCAP directory
containing /imu, /image and /camera_info. Retain the original /odom and
compressed stream when recording for end-to-end comparisons. Keep the
recordings private. The last four commands need a measured board in view.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91
python3 tools/benchmark_vio.py "$BAG" trace.npz --warmup-ms 250 --trace-map \
  --slam-yaml config/indoor15.yaml --rig-yaml config/uno_phone_rig.yaml
python3 tools/benchmarking/indoor_report.py trace.npz
python3 tools/calibrate_rig.py extract "$BAG" board.npz --square-mm 23
python3 tools/benchmarking/indoor_report.py trace.npz --cache board.npz --bag "$BAG"
python3 tools/benchmarking/metric_drift.py board.npz config/uno_phone_rig.yaml trace.npz --bag "$BAG"
python3 tools/diagnostics/velocity_report.py board.npz config/uno_phone_rig.yaml trace.npz --bag "$BAG"
```

The replay JSON separates paced frames from sync losses. The image timing
array contains count, mean and p95 in milliseconds. Map admissions differ
from MSCKF accepted tracks. The offline report does not measure ROS scheduling.

For a live recording with /camera_info on every image and the matching
rig file, export the actual published poses and compare only shared times.
Use a fresh filename for the export.

```bash
python3 tools/benchmarking/live_trace.py "$BAG" config/uno_phone_rig.yaml online.npz
python3 tools/benchmarking/metric_drift.py board.npz config/uno_phone_rig.yaml online.npz trace.npz --bag "$BAG"
```

Validation of the staged checkout passed the phone FPS JavaScript test and
207 Python tests. The standalone hardware protocol test was excluded to keep
the running serial publisher as the only owner of the Uno.
