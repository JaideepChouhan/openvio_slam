# Live Indoor15 benchmark after metric motion

December 28, 2026 · Dell Latitude 7490 · i7-8650U · ROS 2 Jazzy · [tested code](https://github.com/JaideepChouhan/openvio_slam/tree/1764d93)

## Test setup

The same Uno, fixed landscape phone and [measured rig](../../../config/uno_phone_rig.yaml)
were used with motor power disabled and the laptop on AC. Phone v9 on
Developers Wi-Fi, 15 FPS selected. The relay reported 640×480 throughout
the image path with no canvas turn. The [Indoor15 profile](../../../config/indoor15.yaml)
limits tracking to 80 features and 12 clones and display storage to 8,000
points. VIO uses one OpenCV and one BLAS thread. JPEG frames pass through
the TLS relay, rosbridge and camera bridge. Odometry, TF, path, map and
the dashboard server ran together. A dashboard WebSocket client was
connected during each measured motion window. No motor commands were sent.

The laptop showed an 8×6 inner-corner checkerboard with 23 mm squares.
The user kept the measured 207 mm width and zoom fixed. Three manual
out-and-back cycles were requested in each direction. The requested
distances serve only as instructions. Reference poses come from the
observed corners. These images and calibration are shared with the
estimator, so this checks consistency. There is no external motion
capture or independent distance reference in the room.

### What was measured

* The stationary interval lasted 60 seconds after initialization.
  A read-only dashboard client ran for this window and another connected
  about 8 seconds in. No image recorder ran during that interval.
* The first sideways trigger preceded sustained motion. A second local
  recorder covered the return. To form a single continuous clip, keep
  the first recording and append only messages newer than its last
  header per topic. The second recording contained the last timestamp of
  each of the five streams exactly once. No missing poses were filled in.
  The 40 s CPU sample includes the approach to motion and part of the
  overlap. It is not a pure moving-only average.
* The forward and room profiles each sample 60 seconds of movement and
  settling. These runs use one recorder. Each motion recording includes
  a short pre-trigger interval. Recordings and images remain local.
* Stream rates use header spans. Match odometry to camera metadata by
  undoing the −45.764903 ms camera offset. Count absent poses only within
  the odometry span. Missing poses can include pacing, expired work or
  sync rejection. Queue counters are separate. Header age measured at
  the live profiling subscriber includes the time offset.

## Live transport and reliability

| Recording | Duration | IMU Hz | Camera Hz | Odometry Hz | Missing poses | Largest camera / pose gap |
|---|---:|---:|---:|---:|---:|---:|
| Sideways | 105 s | 99.61 | 15.00 | 14.89 | 12 / 1575 (0.76%) | 94.7 / 318.8 ms |
| Forward | 73 s | 99.61 | 15.00 | 14.86 | 10 / 1095 (0.91%) | 120.3 / 241.1 ms |
| Room, after restart | 73 s | 99.62 | 14.03 | 13.96 | 5 / 1024 (0.49%) | 409.6 / 409.6 ms |

In all three clips the longest IMU header interval was 11.1 ms. The
room's largest camera gap already appeared on the compressed topic. The
matching odometry gap contains no intervening camera stamps. Processing
more frames in VIO could not have filled that interval. In contrast,
four camera stamps were inside the longest sideways pose gap.

Compressed payloads averaged 3.40, 3.32 and 3.61 Mbit/s, excluding
protocol overhead. The decoded BGR payload alone was about 13.8 MB/s at
15 Hz, before additional copies or subscribers. The recorder saw
compressed header age p95 of 63.0, 63.5 and 64.1 ms and camera metadata
age p95 of 81.2, 77.0 and 78.0 ms. Differences between percentiles
are not stage durations. The phone's own CPU and battery use were not
instrumented.

**The continuous run failed during repositioning.** The last logged
pre-fault sample had 4,968 frames, zero paced out, 32 worker drops
(2 overflows, 30 expirations) and 1,170 map points. The lateral test
produced 791 admissions, then another 379 during the forward test.
After the restart, the last sampled room counters were 1,658 frames,
5 expirations, no overflow and 588 map points. These are sampled
cumulative totals, not exact recording boundaries or unique landmarks.

### Sensor failure between recordings

At 14:06:05 IST while changing scenes, the timeline detected a 388 ms
IMU gap. Another gap measured 12.755 s. The USB device remained open.
Two diagnostic snapshots showed 0 Hz, 36,670 accepted packets, zero
bad checksums, one successful MPU retry and three full recovery events.
The last firmware record was `tick=384241 first=5 retry=5 who=ff power=ff gyro=ff accel=ff`.

The local Arduino AVR Wire implementation defines code 5 as a timeout.
The [firmware](../../../firmware/robot_controller/robot_controller.ino) and
[diagnostic format](../../experiments/06-reliability/gaps.md) leave unread registers at FF. This
locates a real failure on the Uno-to-MPU transaction path. It does not
identify a particular wire, power rail or failed sensor. CPU load cannot
explain that firmware error by itself.

Restarting the serial publisher restored samples. The timeline observed
an 81.485 s gap including recovery and the operator restart. The original
launch parent also exited, so the whole stack was relaunched before
the room test. At the end the new publisher reported 99.5 Hz, 13,099
packets and zero checksum errors, retries or full recoveries. The
counter reset matters. Concatenating these sessions would hide the fault.
No firmware, wiring, motor commands or calibration settings were changed.

## Live computation

100% CPU means one logical laptop core. Each column uses two-second
process samples. PSS apportions shared pages between processes. The
totals include the seven component groups below, with both TF processes
grouped together. They exclude the browser, phone, operating system,
launch supervisor, recorder and benchmark tools. Recording can still
change the stack's work through middleware and host contention.

| Component or measure | Still, 60 s | Lateral, 40 s | Forward, 60 s | Room, 60 s |
|---|---:|---:|---:|---:|
| VIO CPU | 60.10% | 61.17% | 58.89% | 55.48% |
| Dashboard server | 43.32% | 43.32% | 41.73% | 37.16% |
| Serial IMU | 21.98% | 22.55% | 21.83% | 20.98% |
| Camera bridge including JPEG decode | 9.03% | 9.87% | 9.18% | 8.50% |
| rosbridge | 6.00% | 6.02% | 5.58% | 5.52% |
| TLS relay | 2.30% | 2.18% | 2.12% | 1.98% |
| Static TF | 0.18% | 0.45% | 0.22% | 0.22% |
| **Mean CPU** | **142.91%** | **145.57%** | **139.56%** | **129.84%** |
| Total CPU p95 | 196.36% | 171.59% | 173.49% | 167.18% |
| End PSS, MiB | 382.50 | 380.41 | 391.54 | 385.55 |
| Odometry Hz during profiling | 14.93 | 14.93 | 14.84 | 14.04 |
| Header age median / p95, ms | 125 / 294 | 130 / 259 | 125 / 277 | 122 / 250 |
| Sampled package temperature, °C | 67–94 | 70–88 | 69–86 | 69–87 |

The room p95 was 249.83 ms. A second overlapping 30 s lateral sample
covering the return and settling gave 146.16% CPU and 259.69 ms p95.
No increase in the package throttle counter occurred in the three
board windows. The room counter advanced by three. Two-second temperature
samples can miss short peaks. PSS reached about 393 MiB during profiling.
The still window had zero map growth. The run is too short for a
long-term memory claim.

The [previous 15 FPS live test](profile.md) measured 161.59% stationary
and 141.94% lateral CPU. Lateral age p95 moved from 334 to 259 ms and
the fraction of camera stamps without a pose from 2.18% to 0.76%.
Different motion, competing workloads, capture lengths and clients make
these live runs unsuitable for attributing a CPU saving to one change.

## Accuracy on the live outputs

Use the [motion audit](../../experiments/08-scale/motion.md) with one initial rigid
alignment, no fitted scale and the rotating camera offset. The
checkerboard was detected in 1,575 of 1,576 sideways images and all
1,094 forward images. The table uses all live poses matched to a
reference. The targets are at most 3 cm RMS, 3 cm final error and 2°
attitude RMS. Neither movement passed all three.

| Motion | Poses | Camera RMS | Final error | Attitude RMS | Pose / twist gain | Twist vector RMSE |
|---|---:|---:|---:|---:|---:|---:|
| Sideways | 1,561 | 3.59 cm | 4.43 cm | 1.98° | 0.975 / 0.992 | 1.65 cm/s |
| Forward | 1,083 | 3.35 cm | 3.15 cm | 4.54° | 0.959 / 0.965 | 1.57 cm/s |

Gain near one means estimated movement along the reference direction
is close over the selected intervals. It does not ensure that errors
cancel on the way back. In the unmeasured room, the end position was
about 19 cm from the initial estimate. There were no marked endpoints,
so actual return error is unknown.

### Replaying exactly the same inputs

The live estimator had already been running before each trigger. The
offline estimator initialized independently inside each clip and used
all eligible images. For fair version comparisons use the same 250 ms
replay warmup and identical stamps in both replays and the live output.
This changes the evaluation interval slightly from the full live table.
The previous version is `d539697` and the current one is `1764d93`.

![Camera position and attitude errors over the two test recordings](../../assets/plots/indoor15-live.png)

| Motion | Shared poses | Version | RMS / final position error | Attitude RMS |
|---|---:|---|---:|---:|
| Sideways | 1,505 | Previous replay | 10.37 / 13.31 cm | 8.83° |
| | | Current replay | 5.94 / 8.36 cm | 6.12° |
| | | Live | 3.66 / 4.43 cm | 2.02° |
| Forward | 1,029 | Previous replay | 36.23 / 44.57 cm | 32.94° |
| | | Current replay | 17.70 / 26.08 cm | 26.65° |
| | | Live | 3.46 / 3.16 cm | 4.49° |

**Frame selection changes the estimated gyro bias.** In a second current
replay, remove only the camera stamps absent from live odometry within its
span. The full IMU input is unchanged. Removing 12 images on the sideways
run gave 1.69 cm position RMS and 4.92° attitude RMS. Removing 10 on the
forward run gave 5.87 cm and 15.45°. This test reproduces image selection,
not the entire live history. Intentional frame dropping is not a fix.

During the final 15 s of the forward test, the robot was resting.
Both replays had the same 1,494 physical gyro samples. Their mean Z
rate was −0.065°/s. Check the filter bias against that measured rate.

| Forward hold | Mean estimated body Z bias | Predicted world Z residual | Measured filter drift | Published drift |
|---|---:|---:|---:|---:|
| All eligible images | +0.551°/s | −0.618°/s | −0.617°/s | −0.617°/s |
| Live image mask | −0.545°/s | +0.480°/s | +0.480°/s | +0.480°/s |
| Actual live poses | Unavailable | Unavailable | Unavailable | +0.120°/s |

The [hold audit](../../../tools/diagnostics/hold_report.py) rotates the mean gyro minus
mean estimated bias into the world frame at the start of the hold.
It compares the Z component with the net rotation about world Z per
second. The resulting residual predicts the replay drift within
0.001°/s. This explains why heading keeps changing while position
barely moves. It does not identify which earlier Kalman correction
drove the bias. Live ROS odometry carries no filter bias or covariance
for this comparison. Check the feature and zero-velocity bias
corrections around the first divergence before tuning any thresholds.

## Sparse map evidence

Per-point depth is scored offline from admitted feature rays inside the
reference board. Map admissions change with version and live queue
pressure. A larger count can include multiple observations of the same
surface. Live point counts above and replay depth results below measure
different things.

| Input | Replay admissions, old → new | Board rays, old → new | Median absolute depth error, old → new | New p90 | Reference depth |
|---|---:|---:|---:|---:|---:|
| Sideways | 477 → 1,264 | 172 → 437 | 16.17% → 2.68% | 11.84% | 0.606–0.653 m |
| Forward | 319 → 547 | 93 → 164 | 19.92% → 8.26% | 11.29% | 0.375–0.639 m |
| Room | 155 → 485 | No reference | — | — | — |

The new room replay used metric flow for 434 of 972 initialized poses.
At least 15 features were active in over 99% of initialized frames on
all three replays. Good local depth can coexist with global orientation
drift. Separate distance and multi-depth validation are still needed.

## Where replay CPU time goes

The [stage profiler](../../../tools/benchmarking/profile_mapping.py) measures non-overlapping
calling-thread CPU times. Divide each stage total by the count of
processed images to amortize occasional work across all images. IMU
advance includes propagation, zero-velocity work and inertial integration
for the flow observer. Other time includes grayscale conversion, message
handling, Python overhead and instrumentation.

| CPU ms per processed image | Sideways | Forward | Room |
|---|---:|---:|---:|
| IMU advance | 3.87 | 3.42 | 3.78 |
| Undistortion | 1.70 | 1.71 | 1.72 |
| KLT tracking | 1.56 | 1.59 | 1.74 |
| New feature extraction | 1.32 | 1.31 | 0.91 |
| Visual velocity observation | 0.39 | 0.39 | 0.40 |
| Feature lifecycle | 0.52 | 0.54 | 0.59 |
| MSCKF visual updates | 0.72 | 0.79 | 0.79 |
| Clone augmentation | 0.23 | 0.23 | 0.24 |
| Metric motion and map window | 0.14 | 0.16 | 0.16 |
| Sparse triangulation | 0.17 | 0.19 | 0.18 |
| Odometry, path and TF publication | 0.26 | 0.26 | 0.30 |

A separate repeat without stage timers produced identical saved arrays
on every recording. The table below compares uninstrumented sequential
replays. Each is one timing observation per version. CPU includes the
replay process during event handling. Bag loading, JPEG transport,
the dashboard, live scheduling and queue pressure are excluded.

| Input | Replay CPU, previous → current | Image wall p95, previous → current |
|---|---:|---:|
| Sideways | 14.97% → 16.44% | 16.80 → 18.94 ms |
| Forward | 15.35% → 15.29% | 18.13 → 18.04 ms |
| Room | 14.91% → 15.99% | 16.80 → 19.03 ms |

**Pi decision — stay at 15 FPS.** Offline image p95 passes 50 ms, yet
live tail latency, pose accuracy and uninterrupted sensing still fail.
The largest process is VIO. The dashboard and serial publisher together
used about as much CPU as VIO. A sparse map costs little in the measured
replay. Cutting map points first would miss these larger costs. Measure
the same workload on the Pi before changing the feature budget. This
laptop result cannot predict Pi thermals or sustained capacity.

### Repeat the checks

Follow [the live launch instructions](profile.md#reproduction) with
the hardware secured and motor power disabled. Keep the live dashboard
client count and recorder load in the test notes. Use the measured rig
and a confirmed stationary interval at the end. A bag for pose scoring
needs the original images, CameraInfo, IMU and live odometry. Preserve
the compressed stream for latency diagnosis. Use a new output directory
for each run. From the checkout root, source ROS and the workspace.
Set `BAG` and `OUT` to absolute local paths.

```bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=0
python3 tools/benchmarking/profile_pipeline.py --seconds 60 --interval 2 --odom

# After the live capture
export ROS_DOMAIN_ID=91
mkdir -p "$OUT"
rig=config/uno_phone_rig.yaml
args=("$BAG" --warmup-ms 250 --slam-yaml config/indoor15.yaml --rig-yaml "$rig" --trace-map)
python3 tools/benchmarking/live_trace.py "$BAG" "$rig" "$OUT/live.npz"
python3 tools/benchmarking/profile_mapping.py "${args[@]}" "$OUT/profile.npz"
python3 tools/benchmark_vio.py "${args[@]}" "$OUT/full.npz" --reference "$OUT/profile.npz"
python3 tools/benchmark_vio.py "${args[@]}" "$OUT/masked.npz" --live-mask "$OUT/live.npz"
python3 tools/diagnostics/hold_report.py "$BAG" "$rig" "$OUT"/{full,masked,live}.npz --seconds 15

# Checkerboard recordings only
python3 tools/calibrate_rig.py extract "$BAG" "$OUT/board.npz" --square-mm 23
python3 tools/benchmarking/metric_drift.py "$OUT/board.npz" "$rig" "$OUT/live.npz" --bag "$BAG" --motion
python3 tools/benchmarking/metric_drift.py "$OUT/board.npz" "$rig" "$OUT"/{full,masked,live}.npz --bag "$BAG" --motion
python3 tools/benchmarking/indoor_report.py "$OUT/full.npz" --cache "$OUT/board.npz" --bag "$BAG"
```

For the version comparison run the full replay in a separate clean
`d539697` checkout with its own profile and no reference argument.
Use that output instead of the masked trace in the shared-stamp
comparison. Offline verification passed 222 Python tests and the phone
scheduler JavaScript test. The direct serial protocol test was excluded.
