# Indoor15 frame selection and worker backlog

The reference is [Indoor15](../../benchmarks/indoor15/profile.md) at `525c654`. Keep 640×480, the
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

## 3 · Separate sampling phase from lost images

Previously the first delivered image set the 15 Hz grid. On a source near
25 Hz, skipping several startup images changed which later frames reached
KLT. That changes pixel displacement, stop decisions, track retirement,
and which constraints enter the filter. Estimated initial gyro biases
were identical. Suppressing visual Kalman corrections alone still produced
4.19, 9.50 and 3.40 cm position RMS for the three starts. That control
retains optical flow, zero-velocity updates and IMU propagation. Visual
corrections alone cannot account for the variation.

The [profile](../../../config/indoor15.yaml) now sets `frontend.phase_reference: imu`.
Use the first accepted IMU header as a fixed grid origin on the shared
host clock, before integration time correction. A phone configured for
15 FPS sometimes delivers alternating 40 and 80 ms intervals. Allow one
early slot for jitter, exclude duplicates and intervals under a quarter
period, and bound accumulated credit across outages. This is a long-run
rate budget. The queue receives only admitted images. Set
`phase_reference: first_image` to run the earlier sampling control with
the new geometry code. Existing profiles default to that mode.

**Controlled result** on the earlier sideways clip, same IMU start, suppress
initial images for 0, 125 or 250 ms. The original sequential position RMS
values were 8.90, 11.85 and 4.04 cm using each run's own matched board
poses. All three new traces produced the same 769 samples, 4.06 cm RMS,
3.29° attitude RMS and 238 map points. Every saved array compared equal.
This removes dependence on these missing startup frames. A different
IMU start, missing frames during motion, or a different camera clock can
still produce a different estimate.

### Accuracy across recordings

For each row compare cold sequential runs at the 250 ms setting on the
exact intersection of camera timestamps. Use the same 23 mm grid, PnP,
lever arm and rigid initial alignment. Arrows run from the original
Indoor15 to the revised profile.

| Input | Common samples | Position RMS (cm) | Attitude RMS (degrees) |
|---|---:|---:|---:|
| Earlier sideways | 646 | 3.97 → 4.07 | 1.25 → 3.17 |
| Native 15 FPS | 762 | 4.77 → 7.14 | 3.25 → 1.64 |
| Earlier forward-return | 633 | 28.68 → 22.04 | 6.98 → 1.55 |

The native run admitted seven additional images. Median absolute relative
depth error on the board rose from 24.14% to 29.84% (134 scored points
in the revised run). The earlier sideways clip rose from 28.67% to 30.73%
(61 points). Different map samples survive the two runs. The stationary
clip still produced zero points and the room produced 112. All five
sequential replays completed without a reset. The revised native replay
with the observed 18-image mask scored 5.20 cm versus 7.16 cm without
the mask on 753 shared samples. The direction of that change reverses
the first experiment. Frame loss changes the estimate, and retaining
more frames alone cannot solve metric drift.

**Rejected experiments.** On the same native recording, using the current
KLT pair to gate the preceding IMU interval and normalizing flow by its
duration yielded 10.87 cm RMS despite 961 map admissions. Moving camera
augmentation before the visual update produced 15.28° attitude RMS.
These two trials used a grid shifted by the camera calibration offset.
For a separate trial on the selected host-clock grid, uniformly subsampling
each retirement batch to at most 20 visual candidates cut candidates
from 4,381 to 2,767 and image p95 from 22.54 to 18.78 ms. Position RMS
rose from 7.16 to 10.75 cm. Forward-return worsened from 22.36 to
28.38 cm. None of these changes shipped.

## 4 · Keep optical flow and make mapping yield

KLT already tracks sparse image points. ORB replenishes them. Optical
flow across retained frames measures apparent displacement, including
rotation and depth-dependent translation. It cannot reconstruct a
missing image or determine metric translation unaided. Maintain the
physical IMU stream, keep camera corrections, and never insert a synthetic
observation. Display interpolation, if added later, should be separate
from odometry and mapping.

- The old six-entry worker queue discarded every predecessor older than
  180 ms whenever a newer frame existed. Even a transient stall could
  erase multiple useful observations. Keep the same six slots and 180 ms
  normal budget. A paced worker may try up to two additional frame periods
  (maximum 140 ms extra, about 313 ms total at 15 Hz) while wait times
  decrease. If a late frame fails to gain ground, return to the normal
  budget until the worker catches up. Oldest-frame eviction remains in
  force. As before, the last frame alone is subject to the IMU timeline's
  lag check. The queue cannot protect against indefinite overload.
- When a newer frame is waiting or queue delay exceeds one period, skip
  optional display triangulation. The filter already used the tracks.
  No deferred map backlog is created.
- Skip display batches that cannot meet the parallax threshold. For
  minimum Z of d, minimum angle a in radians, pixel tolerance e and
  smaller focal length f, both true ranges are at least d. The two ray
  errors can reduce the true angle by at most 2e/f. A feasible baseline
  is at least `2d sin(max(0,a−2e/f)/2)`. The camera-center bounding box
  diagonal is an upper bound on every available baseline. A smaller
  diagonal rules out the entire batch before DLT.
- Watch `Overflow`, `Expired`, `Late kept`, and `Map skipped busy/baseline`
  separately. The last pair counts batches. The display cloud still has an
  8,000-point ceiling. Voxel fusion requires repeatable metric poses and
  data association. Repeated observations do not yet count as independent
  occupied cells.

## 5 · Timed ROS replay on the laptop

Replay the 55 s native MCAP at recorded receipt intervals on an isolated
ROS domain, shifting all sensor stamps together. Use the decoded images,
CameraInfo and IMU only. Collect the new odometry, never publish old poses.
Run once normally and once with a 300 ms worker sleep at 12, 24 and 42 s.
These injected pauses test a known failure mechanism. They do not identify
what stalled the original live machine. Measurements exclude phone, serial
reader, relay, bridge and dashboard. The original live run is a separate
workload. This is a laptop test, with no Pi performance claim.

| Test | Queue drops | Longest odometry stamp gap | Pose age p95 | Frame work p95 | Position RMS | Attitude RMS |
|---|---:|---:|---:|---:|---:|---:|
| Original, normal | 0 | 121.9 ms | 205.0 ms | 30.54 ms | 5.84 cm | 4.76° |
| Revised, normal | 0 | 97.5 ms | 196.2 ms | 23.96 ms | 7.16 cm | 1.63° |
| Original, injected stalls | 7 | 246.4 ms | 212.9 ms | 29.61 ms | 7.81 cm | 6.27° |
| Revised, injected stalls | 2 | 127.8 ms | 226.9 ms | 27.81 ms | 6.72 cm | 1.82° |

The stressed pair reduced queue loss by 71% and the largest gap by 48%.
The remaining two losses were expirations, with zero overflows. The revised
run kept eight late frames and skipped 35 busy and 71 low-baseline display
batches. Normal replay retained 274 points versus 447 originally. The
peak stressed pose age was still 529 ms. Preserving more observations can
raise latency during recovery.

Frame work covers the image worker's frame processing method after
conversion and IMU advance. Pose age includes transport, scheduling and
the calibrated timestamp shift. Summed process CPU during the instrumented
frame calls fell from 8.55 to 6.99 s in the normal pair and rose from
7.66 to 7.99 s under stalls. Other threads may run inside these intervals.
Host throttling and concurrent work varied. Neither pair establishes
whole-stack CPU or memory savings. The queue retains the same six image
slots, about 5.27 MiB of packed BGR payload at maximum occupancy.

**Decision.** Keep the 15 FPS ceiling. Treat the revised profile as a
repeatable experimental baseline. Before increasing density, isolate
the stop decisions and pose corrections that diverge after a missing
frame. Repeat with physical devices and the Pi before promoting the
profile. No smoothing is applied to the scored trajectory.

## 6 · Reproduce the comparisons

Use a ROS 2 Jazzy shell from the checkout root. Set BAG to a local MCAP
directory with the original /image, /camera_info, /imu and /odom streams.
Use an unused nonzero domain on the laptop. Do not run a robot or another
publisher in that domain. The board check needs the original 8×6 inner
corners and 23 mm squares. Use fresh output names.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 OPENBLAS_NUM_THREADS=1
rig=config/uno_phone_rig.yaml
profile=config/indoor15.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$rig" online.npz
python3 tools/calibrate_rig.py extract "$BAG" board.npz --square-mm 23
for start in 0 125 250; do
  python3 tools/benchmark_vio.py "$BAG" "trace-$start.npz" --warmup-ms "$start" \
    --slam-yaml "$profile" --rig-yaml "$rig" --trace-map
done
python3 tools/benchmark_vio.py "$BAG" masked.npz --warmup-ms 250 \
  --slam-yaml "$profile" --rig-yaml "$rig" --trace-map --live-mask online.npz
python3 tools/benchmarking/metric_drift.py board.npz "$rig" trace-250.npz masked.npz --bag "$BAG"
python3 tools/benchmarking/indoor_report.py trace-250.npz --cache board.npz --bag "$BAG"
```

Use the earlier sideways clip for the three startup runs and the native
15 FPS clip for the mask. For the original sampling control, copy the
profile and change only `phase_reference` to `first_image`. With the same
mask, the resulting state arrays matched the original implementation to
2.2 × 10⁻¹¹ and the gate decisions and map timestamps agreed exactly.

For a timed trial use two terminals with the same exported environment.
Start a fresh worker for each pass. Use the worker command without
`--pause-at` for the ordinary case. The sleep is confined to the replay
tool. Stop the worker after the source finishes. The source preloads
images to isolate disk timing, about 725 MiB just for this clip's decoded
pixels. This temporary benchmark memory is outside the deployment budget.

```bash
# Terminal one
python3 tools/benchmarking/queue_stress.py worker --pause-at 12 24 42 --stall-ms 300 > worker.jsonl

# Terminal two
python3 tools/benchmarking/queue_stress.py source --no-split-imu "$BAG" timed.npz
python3 tools/benchmarking/metric_drift.py board.npz config/uno_phone_rig.yaml timed.npz --bag "$BAG"
```

For the original queue control, use the same tool in a separate checkout
of `525c654`, copying only the stress script into its tools directory.
The initial timed pairs used a local version of the two-process harness.
The packaged version uses monotonic scheduling, waits for discovery and
exports world velocities for the standard pose scorer. Its ten-second
smoke test with one pause produced 95 ordered poses. The clean staged
suite passed 214 Python tests and the phone FPS JavaScript test. The
direct serial protocol test was excluded. No physical devices were used
for these replays.
