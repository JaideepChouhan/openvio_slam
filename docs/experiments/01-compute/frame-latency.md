# Indoor15 frame latency and MSCKF batching

December 30–31, 2026 · i7-8650U · ROS 2 Jazzy · baseline `37650fe`

**The slow frames had two sources.** Computing many visual constraints
together and catching up on IMU samples created bursts of work. At other
times the image worker was ready to run but the host was busy. Batching
the geometry reduced visual-update CPU time by 62% across three recordings.
The changes keep the 15 FPS ceiling, 80 active tracks, 12 camera clones,
IMU rate, single OpenCV and BLAS threads, map limits and queue policy.

## Where the elapsed time went

The [previous experiment](multicore.md) found consecutive 133, 170 and
108 ms frames. It had no internal stage timers. We replayed the same
[December 29 recordings](../../benchmarks/indoor15/dec-29.md) with probes
on the original code. The next run reproduced long frames. Its timing does
not reconstruct what ran on the laptop during the earlier trial.

For each frame we measured wall time from dequeue through odometry
publication, image-thread CPU time, and Linux runnable wait from the
second field of `/proc/thread-self/schedstat`. A stage wall time **includes**
its own scheduling and blocking delays. Adding runnable wait to a stage's
wall time would double count it.

| Diagnostic replay | Frames over 130 ms | Example frame | Largest measured stage | Runnable wait during whole frame |
|---|---:|---:|---|---:|
| Room 1, logical CPUs 0–3 | 5 / 316 | 203 ms | IMU advance 142 ms, including 88 ms for zero velocity | 59 ms |
| Sideways, automatic | 7 / 338 | 170 ms | MSCKF visual update 112 ms | 17 ms |
| Room 1, automatic | 2 / 321 | 158 ms | IMU advance 107 ms | 71 ms |

Across those 14 frames we measured 2.59 s of wall time, 1.12 s of worker
CPU and 0.96 s waiting to run. About 0.51 s remains unattributed. On CPU,
IMU advance used about 366 ms and visual updates 316 ms. The slowest
358 ms frame alone spent 231 ms waiting for CPU. Five images expired in
the first room run and seven in the sideways run. No package throttle
count increase was observed inside the scored intervals. Frequency and
background activity varied. We cannot identify a particular competing
process from these traces.

## What changed

1. **Visual measurements.** A camera window can retire many tracks at once.
   The [filter](../../../openvio_slam/estimator/msckf.py) groups tracks by
   their exact ordered list of surviving clone IDs. Groups of up to 16
   share camera matrices and use batched [triangulation](../../../openvio_slam/map/triangulator.py)
   and QR. Each feature retains its own parallax, depth, reprojection,
   rank and innovation tests. The filter restores the original row order
   before the joint update. A failed matrix factorization retries tracks
   individually. The chunk limit bounds temporary matrices on the Pi.
2. **IMU processing.** Every frame advances roughly six or seven IMU
   intervals, sometimes more after a gap. The rotation increment and right
   Jacobian now reuse the same angle and skew matrix. Zero-velocity and
   visual corrections rotate the IMU and camera clones in one batch and
   reuse the reset row indices. All physical samples, Joseph covariance
   corrections and clone cross-covariances are retained.
3. **Image rectification.** The [camera model](../../../openvio_slam/frontend/undistortion.py)
   compiles the two float maps into OpenCV's linear interpolation indices
   at initialization. Persistent map storage falls from 8 to 6 bytes per
   pixel, saving 600 KiB at VGA. A regression checks pixel equality.
   This saving concerns rectification tables only.

## Controlled sequential replay

Both revisions ran on AC on December 31 with identical recorded samples,
one OpenCV thread, one BLAS thread and a 250 ms warmup. We played Sideways,
Room 1 and Forward on the baseline and reversed the order for the updated
filter. Timing covers the estimator replay loop including sparse mapping
and probes. Bag loading and JPEG decoding are outside this loop. Earlier
battery runs were excluded from timing comparisons.

| Recording | Images | CPU seconds before → after | p95 image wall ms before → after | Visual update p99 CPU ms before → after |
|---|---:|---:|---:|---:|
| Sideways | 1,088 | 11.18 → 9.71 | 17.37 → 15.51 | 16.47 → 5.53 |
| Forward | 1,089 | 10.27 → 10.09 | 15.86 → 16.40 | 12.23 → 4.86 |
| Room 1 | 965 | 10.30 → 8.52 | 17.75 → 14.80 | 3.89 → 1.86 |

Over 3,142 images, CPU fell **31.75 → 28.33 s (10.8%)**. Visual updates
used 1.97 → 0.75 s, IMU advance 10.70 → 9.41 s and rectification
5.14 → 4.58 s. The visual p99 includes zero cost for frames without an
update. The forward p95 wall time increased 0.54 ms. Small differences
are sensitive to host load and run order.

The 2,997 output stamps, 17,597 candidate decisions, 1,723 accepted tracks,
velocity samples, metric mode flags and 1,639 map observation stamps
matched. Maximum 3D position difference was below 3×10⁻¹¹ m. Reordering
floating-point operations changed internal filter state entries by up to
5.7×10⁻⁹. This verifies agreement with the original trajectory on the same
inputs. It cannot establish absolute accuracy in the room.

The [14 slow frames](slow-frames.csv) are from the three December 30
diagnostic replays in table order (`base1`, `base2`, `base3`). All stage
columns there use **thread CPU**, unlike the stage wall examples above.
Propagation and zero velocity are included in IMU advance. Start and end
frequencies are instantaneous Linux readings on the executing logical CPU.
The worker can migrate between samples.

## ROS replay at recording speed

We followed the [multicore experiment](multicore.md) on AC after a
restart. Each 32 s replay used a fresh filter, the JPEG bridge, VIO with
sparse mapping, and a dashboard server with one loopback WebSocket reader.
The input driver delivered the same compressed images and IMU at recorded
arrival times. We measured camera stamps from second 8 inclusive to 31
exclusive, matching poses after undoing the −45.764903 ms offset. Room 1
supplied 13.97 FPS and Sideways 15.00 FPS. Shared 4 limits the three
processes to CPUs 0–3. It was a diagnostic control only.

| Replay | Poses / images | Over 66.7 ms | Service p95 / max ms | Age p95 ms | VIO CPU % | Three processes CPU % |
|---|---:|---:|---:|---:|---:|---:|
| Sideways before | 345/345 | 2 | 48.6 / 96.4 | 166.2 | 51.9 | 96.8 |
| Sideways after | 345/345 | 0 | 39.3 / 55.9 | 162.1 | 49.6 | 92.8 |
| Room before | 321/321 | 0 | 46.5 / 59.3 | 190.2 | 46.9 | 84.0 |
| Room after | 321/321 | 2 | 43.4 / 102.5 | 203.5 | 46.5 | 84.7 |
| Shared 4 before | 321/321 | 8 | 55.0 / 95.8 | 206.7 | 48.6 | 83.8 |
| Shared 4 after | 321/321 | 12 | 56.9 / 119.4 | 213.5 | 52.9 | 95.9 |

CPU is mean process CPU, with 100% equal to one logical CPU. The
baseline Shared 4 window saw 18 package throttle counter increments.
The updated Shared 4 run used more CPU and missed the 66.7 ms service
target four more times despite faster visual updates. We kept automatic
scheduling. A short trial on this host cannot establish a scheduling
policy for the Pi.

Both default scenes improved at p95 and delivered all 666 poses. They
still had two frames over budget in each revision. The updated room
outlier at 28.878 s took 102.5 ms, including 54.2 ms in IMU advance
(33.0 ms in zero-velocity updates). Its visual update cost was zero.
The worker used 61.7 ms of CPU and waited 1.5 ms runnable. It started
and ended on CPUs reporting 1.1 and 0.8 GHz. This is evidence of
remaining timing variability, not proof of a single power-management cause.
The p95 room pose age increased 13.3 ms.

The December 31 baseline also stayed below 130 ms. These pairs validate
the reduction in estimator work but cannot prove the December 30 host
stalls have disappeared. The next useful test is sustained on-device
timing, especially IMU service under load.

The 66.7 ms target applies to worker service. Pose age includes input
delay, queueing, processing and the corrected exposure timestamp. These
short tests exclude the phone, Wi-Fi, USB and browser rendering. No CPU
settings, scheduling priorities or queue limits were changed for deployment.

## Repeat the check

In a sourced ROS workspace set `BAG` to a local December 29 capture.
Run this first at the baseline and again at the updated revision with
different output paths. The profiler runs the estimator offline. It prints
the five slowest published frames with stage CPU in its last JSON line on
the updated version.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT" \
    --cv 1 --warmup-ms 250 --trace-map \
    --slam-yaml config/indoor15.yaml --rig-yaml config/uno_phone_rig.yaml
```

Add `--reference "$BASELINE_NPZ"` to the second invocation to check stamps,
decisions, output states and covariance. The existing profiler reports
percentiles over invocations. For the table's per-image p99, our temporary
timers also counted frames with no visual update as zero. For a live Pi
trial use [the thread monitor](../../../tools/benchmarking/profile_pipeline.py)
and the VIO queue logs alongside a recording. Check sustained service times,
CPU frequency, missed poses and map growth with navigation running before
increasing FPS or adding threads.
