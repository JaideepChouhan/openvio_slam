# Why a healthy 100 Hz IMU missed camera frames in ROS replay

January 2, 2027 · [Previous heading benchmark](heading-and-stops.md) · [Indoor15](profile.md) · [Timing analysis](../../../tools/benchmarking/imu_timing.py)

**Keep the 50 ms wait, 100 Hz IMU and 15 FPS camera.** The measured
timeout occurred between the replay publisher writing a sample and DDS
reporting receipt in the worker. The old replay put the IMU on the same
ROS participant as the camera. It bypassed the robot's dedicated local IMU
transport. The [replay tool](../../../tools/benchmarking/queue_stress.py)
now runs a separate IMU sender using the same transport selection and
reliable publisher history depth of ten as the real driver.

The real [IMU driver](../../../openvio_slam/imu/imu_publisher_node.py)
already uses that setup. This is a replay fix. No extra process runs on
the robot. We did not change firmware, queue capacity, sensor timestamps,
the camera offset, estimator equations or motion thresholds.

## From sensor time to a missing pose

For interpolation, the estimator needs the first IMU sample at or after
the adjusted camera time. This is the right bracket. If it is unavailable,
the worker waits up to 50 ms. A timeout discards that image before tracking.
The image queue can report zero drops even when a pose is missing.

We traced the publisher schedule, publish duration, DDS timestamps,
actual subscriber callback and timeline wait on the same laptop. The
first combined replay had a 335 ms DDS delay at startup. It still produced
all expected poses. The second combined replay caught two timeouts during
tracking, 9.29 and 9.38 seconds after the first timeline request.

| Measured delay on the required IMU sample | First miss | Second miss |
|---|---:|---:|
| Replay schedule to start of publish | 0.57 ms | 0.72 ms |
| Time spent in publish | 0.23 ms | 0.46 ms |
| DDS source to DDS receipt | **232.97 ms** | **142.89 ms** |
| Receipt to Python callback | 0.52 ms | 4.30 ms |
| Callback completed after timeout | 92.73 ms | 10.06 ms |

The publisher continued writing at about 10 ms intervals during the first
gap. The subscriber received a burst of successive samples together.
The separate intervals can overlap, so do not sum the rows. The delay
is localized to DDS delivery. These timestamps cannot distinguish a
retransmission from a middleware stall or prove the precise internal
mechanism. A [previous discovery experiment](../../experiments/06-reliability/gaps.md)
found a shared-memory delay, but that does not establish the cause of
each event here. The earlier 998 ms pose gap had no such trace.

Ten other misses in the second combined run occurred much later, around
72–75 seconds, with camera work queued. Classify these separately from
the two IMU timeouts. A longer interpolation wait would not repair them.

## What was already in the recordings

The [per-run counts](imu-timing.csv) cover **11 recordings**, 149,024 IMU
messages and 21,862 images including recording boundaries and startup.
The 21,086 previous publication timestamps define the comparison set.
We apply the rig offset of −45.764903 ms once. For each target, subtract
the logged image arrival from the logged arrival of its right bracket.
A negative value means the bracket was already present at the recorder.

- The largest IMU header interval was 11.1 ms on every recording.
- Recorder arrival gaps reached 331.69 ms. The duration of a callback
  gap alone cannot tell us whether a particular image had to wait.
- Only five right brackets arrived later than the corresponding image.
  The largest positive offset was 30.42 ms. All five occurred in the
  continuous December 29 and 30 recordings.
- On the 39 cm clip, every required right bracket arrived at least
  38.31 ms before its image at the recorder.

This is a timing audit against previously published frames, with no
assumption about missing frames outside that set. Logger arrival times
cannot reconstruct the exact scheduling of another subscriber. We ran
full ROS delivery tests on two clips and used the timing audit on all eleven.

## Recorded arrivals through ROS

We ran both 640×480 recordings at their original cadence with one OpenCV
thread, one BLAS thread and the 80-feature limit. Both modes use the same
odometry and TF subscribers. Each trial starts a fresh worker. The two
39 cm combined runs came first. For 36 cm the separate sender ran first.
A preliminary attempt stopped before replay because the publisher count
check failed. The source now waits for graph discovery to finish and
still refuses duplicate publishers.

| Clip and replay mode | Max IMU DDS ms | Max timeline wait ms | IMU timeouts during pose interval | Image queue drops | Poses / expected | Pose age p95 ms |
|---|---:|---:|---:|---:|---:|---:|
| 39 cm combined 1 | 335.40 | 50.52 | 0 | 0 | 1,164 / 1,164 | 218.84 |
| 39 cm combined 2 | 232.97 | 50.35 | 2 | 10 | 1,152 / 1,164 | 248.80 |
| 39 cm separate 1 | 57.44 | 1.79 | 0 | 7 | 1,157 / 1,164 | 275.15 |
| 39 cm separate 2 | 7.26 | 0.48 | 0 | 0 | 1,164 / 1,164 | 204.98 |
| 36 cm combined | 3.60 | 0.24 | 0 | 0 | 1,072 / 1,072 | 177.84 |
| 36 cm separate | 2.53 | 0.59 | 0 | 0 | 1,072 / 1,072 | 183.57 |

Maxima include startup. The first combined run had five right-bracket
timeouts before the first pose. At startup the subscriber also ignores
IMU callbacks before camera calibration is available. Those five events
cannot all be attributed to DDS. No separate-sender run had a timeout,
including startup. Each worker received the original sequence of IMU
headers with one common clock shift. TF composition passed on every
published pose. Three zero-timeout trials do not establish a hard bound.

### Accuracy and Pi budget

| Clip and replay mode | Map position RMS cm | Map attitude RMS ° | Local position RMS cm | Mean worker CPU ms | Processing p95 ms | Over 66.67 ms |
|---|---:|---:|---:|---:|---:|---:|
| 39 cm combined 1 | 2.166 | 1.309 | 3.108 | 14.89 | 32.09 | 4 |
| 39 cm combined 2 | 3.396 | 2.336 | 4.190 | 15.66 | 35.10 | 9 |
| 39 cm separate 1 | 1.460 | 0.883 | 1.898 | 18.89 | 43.61 | 12 |
| 39 cm separate 2 | 2.166 | 1.309 | 3.108 | 13.58 | 29.11 | 2 |
| 36 cm combined | 1.752 | 0.885 | 2.106 | 12.11 | 25.01 | 0 |
| 36 cm separate | 1.752 | 0.885 | 2.106 | 12.00 | 24.24 | 1 |

Compare the complete pairs. They returned the same pose scores at the
same timestamps. Missing frames change the trajectory and the scoring
set. The apparently lower error on the incomplete separate run is no
evidence of an accuracy gain. We used the same [camera-center scoring
method](heading-and-stops.md) and no fitted scale.

Processing covers the instrumented frame method through publication,
including the initialization call that completes startup. It excludes
the IMU wait, image conversion and rectification. CPU covers process
time during that method, including concurrent callbacks. Pose age uses
the corrected pose timestamp and includes transport. The first separate
39 cm run exceeded the 250 ms pose-age target. It was also the only
trial with a package throttle counter increase. Peak temperatures across
the six tests ranged from 81 to 89 °C. Host load varied. No speedup claim
is justified. The offline sender and optional event logs cost laptop
memory and CPU. The live Pi pipeline has no additional work. A full
[Pi benchmark](../raspberry-pi/budget.md) is still needed.

## Reproduce

From the repository root with ROS Jazzy and the workspace sourced,
set `BAG` to a short MCAP folder and `OUT` to a fresh directory.
Keep plenty of RAM for decoded frames. Use an unused ROS domain in
both terminals. No robot, controller, camera or dashboard is required.

```bash
export OPENBLAS_NUM_THREADS=1 OPENVIO_CV_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93
mkdir -p "$OUT"
python3 tools/benchmarking/queue_stress.py worker --stall-ms 0 \
  --timing "$OUT/rx.npz" > "$OUT/worker.log" 2>&1
```

In the second terminal with the same environment, run the source.
Add `--no-split-imu` to repeat with the historical combined sender.

```bash
python3 tools/benchmarking/queue_stress.py source --verify-frames \
  --timing "$OUT/tx.npz" "$BAG" "$OUT/queue.npz"
```

Stop the worker with Ctrl+C after the source exits so the worker
writes its timing trace. Use the `--trace-local` file from the
[sequential run](heading-and-stops.md) as `LOCAL`.

```bash
python3 tools/benchmarking/imu_timing.py replay "$OUT/tx.npz" "$OUT/rx.npz"
python3 tools/benchmarking/imu_timing.py recorded "$BAG" "$LOCAL"
```

The separate process schedules original arrival times against the same
monotonic origin as the camera. The shared epoch shift preserves relative
sensor times. Check for `"imu_loopback": true` in the source output on
Jazzy with local Fast DDS. Explicit DDS settings are respected. The
control changes the publisher process, transport selection and history
depth together. It does not isolate the contribution of each.

**Next step** — profile camera queue expiry under competing laptop load.
Preserve the current sensor limits. Use direct hardware timing before
changing any live driver behavior.

## Verification

The timing tool reproduced the timing CSV from all eleven raw MCAP
recordings. The clean staged export passed 352 Python tests and the
working copy passed 354, including pre-existing local calibration tests.
The phone scheduling check, firmware simulations, Markdown link validation,
ROS package build and launch argument check passed. No raw sensor data
or images are included in the report.
