# Why a 100 Hz IMU fell behind in OpenVIO-SLAM

> **Follow-up** · The [optimization log](optimizations.md) documents the subsequent permanent changes, full recording comparison and live validation. The rest of this report describes the original experiment.

**A stationary VIO performance case study** · ROS 2 Jazzy · [Code tested at b0b6c80](https://github.com/JaideepChouhan/openvio_slam/tree/b0b6c802edad249d4cac34349a4e611bd15367af)

The IMU publisher delivered about 100 samples per second. In a 40-second interval, the estimator processed only 34.8 per second while consuming most of an eight-thread laptop. **Limiting OpenBLAS to one thread restored about 100 IMU callbacks per second and cut sampled live estimator CPU use by about 80%.** Camera resolution, feature settings, filter equations and sensor rates stayed the same.

The most useful clue was a deadline. At 100 Hz a new measurement arrives every **10 ms**. Even in sequential replay, the original IMU callback alone averaged **10.50 ms**, before accounting for the camera's competing work.

> **Change status.** Only the running estimator was restarted with `OPENBLAS_NUM_THREADS=1`. That reset its odometry origin. OpenCV's thread limit was tested separately in offline replay. This report introduces no runtime defaults, algorithm changes or permanent fixes. A normal launch can reproduce the original problem.

## 1. Locate where the measurements disappear

The test used an Intel Core i7-8650U laptop with four physical cores, eight logical CPUs and 16 GB RAM. The robot was stationary. A phone streamed 640 × 480 images at roughly 15 Hz. An Arduino sent MPU-9250 measurements over USB at 100 Hz. The [active configuration](../../../config/slam.yaml) requested 80 features and a 12-pose window. The software environment used Python 3.12.3, NumPy 1.26.4, SciPy 1.11.4 and OpenCV 4.11.0.

Three separate observations helped locate the bottleneck.

1. **Check the source.** A 70-second recording contained 6,791 IMU samples over 68.17 seconds of IMU timestamps, or 99.60 Hz. It also contained 1,006 decoded images at 14.93 Hz and 778 odometry messages at 11.63 Hz. Topics started at different times during discovery. IMU and image timestamps each increased monotonically. This does not establish synchronization between devices.
2. **Check the consumer.** The [VIO diagnostics](../../../openvio_slam/ros/vio_node.py#L900) reported 33–55 Hz in sampled windows. The displayed rate uses clipped timestamp intervals. To cross-check it, subtract cumulative counts between log entries. The original count rose from 16,399 to 17,791 in 40.0 seconds, giving (17,791 − 16,399) / 40.0 = **34.8 callbacks per second**.
3. **Check individual threads.** Seven workers together consumed about 511% CPU in a four-second sample. The entire estimator consumed 639%. Linux reports 100% for one fully occupied logical CPU, so the laptop's maximum on this scale is 800%. Available memory was about 10 GB and swap usage was zero.

### Live measurements

| Measure | Original process | One OpenBLAS thread |
|---|---:|---:|
| Estimator CPU, sampled with pidstat | 638.65% | 128.23% |
| Whole laptop busy, sampled with mpstat | 98.88% | 30.67% |
| CPU package temperature, spot reading | 98°C | 79°C |
| IMU callbacks per second, count differences | 34.8 | 99.7 |
| Processed frames per second, count differences | 11.5 | 14.7 |
| Image queue drops as a share of processed plus dropped frames | 23.3% | 1.7% |
| Recent mean frame processing time in logs | 69–84 ms | 23–30 ms |

The original counter interval lasted about 40 seconds. Frames increased by 458 and drops by 139. The optimized interval lasted about 20 seconds. Frames increased by 294, drops by 5 and IMU callbacks by 1,993. The drop fraction is `drops / (processed + drops)`. It excludes losses upstream of the image queue.

CPU, temperature and callback measurements came from separate live intervals. The original and final process CPU samples lasted four and twelve seconds respectively. The temperature readings describe those moments. Thermal throttling counters rose under load and stayed flat in the final sample. These observations motivated the controlled test below.

## 2. Understand why parallelism hurt

The [MSCKF](../../../openvio_slam/estimator/msckf.py#L50) keeps 15 inertial error states and six error states for each historical camera pose. With 12 poses, the covariance is just **87 × 87**. One dense double-precision copy occupies about 59 KiB.

The filter frequently multiplies small matrices during propagation and correction. NumPy's OpenBLAS backend can recruit multiple CPU threads for linear algebra. For small operations, coordinating workers can take longer than the arithmetic saved. OpenCV also has a worker pool. Both compete with the ROS executor and the image worker. The thread-count experiment isolates a large cost associated with this parallelism. It does not measure the exact fraction spent waiting, scheduling or doing arithmetic.

There is a second source of delay in the application itself.

- The [IMU callback](../../../openvio_slam/ros/vio_node.py#L363) acquires the estimator lock for preintegration, propagation and motion constraints.
- The [image worker](../../../openvio_slam/ros/vio_node.py#L488) holds the same lock during feature management, visual correction and camera-state augmentation.
- If the IMU callback waits on the lock, the single-threaded ROS executor also delays other callbacks. The IMU subscription retains ten samples, about 100 ms at 100 Hz. The image worker has a separate two-frame queue and discards stale images.

A long correction can therefore affect both streams. A missed IMU sample removes information about motion between poses. A skipped image increases the distance that features must travel between successful tracks. The recorded rate alone cannot tell us how much trajectory error either effect caused.

## 3. Replay the same work and change one setting at a time

The benchmark read the first 14 seconds of usable events after camera calibration arrived. It used six seconds for warm-up and timed the next eight seconds in bag order. Each measured run processed **798 IMU samples, 120 frames, 717 Kalman updates and 42 feature-update batches**. The 717 updates include stationary corrections. They are not a count of successful visual updates.

Messages were loaded before timing. The harness called the node's IMU callback and image processing functions sequentially in a separate ROS domain. Grayscale conversion, rectification and odometry publication were included. Live network transport, bag reading, real-time pacing, executor scheduling and competing callbacks were excluded. The live stack remained running during replay.

| OpenBLAS threads | OpenCV threads | Elapsed seconds | Process CPU-seconds |
|---:|---:|---:|---:|
| 1 | 8 | 3.028 | 5.790 |
| 1 | 1 | 3.133 | 3.105 |
| 8 | 8 | 12.714 | 65.221 |
| 1 | 1 | 3.246 | 3.239 |
| 1 | 8 | 3.376 | 6.351 |

**Elapsed time** answers whether the estimator can keep up. **Process CPU time** sums work across the process's threads. Eight seconds of input took 12.714 seconds to process with both pools set to eight. With both set to one, the mean elapsed time was 3.190 seconds, about four times faster. CPU work fell from 65.221 to 3.172 CPU-seconds, about 95% less for this replay.

The OpenCV comparison illustrates why both metrics matter. With OpenBLAS already limited, changing OpenCV from eight threads to one barely changed mean elapsed time (3.202 versus 3.190 seconds), yet nearly halved CPU work (6.071 versus 3.172 CPU-seconds). That leaves time for other processes. Energy consumption was not measured.

### Which operations changed?

Each entry below is time per invocation in milliseconds from the eight/eight run and the first one/one run. P95 is the time at or below which 95% of invocations finished. Rows overlap because callbacks call the methods listed below them.

| Operation | Calls | Original mean | One/one mean | Original P95 | One/one P95 |
|---|---:|---:|---:|---:|---:|
| IMU callback | 798 | 10.50 | 1.44 | 29.37 | 2.45 |
| IMU propagation | 798 | 4.12 | 0.32 | 14.78 | 0.52 |
| Kalman correction | 717 | 5.57 | 0.66 | 17.63 | 1.15 |
| Preintegration | 798 | 0.92 | 0.33 | 1.10 | 0.58 |
| Frame processing after rectification | 120 | 34.00 | 14.32 | 137.25 | 55.29 |
| Visual update batch | 42 | 42.39 | 14.22 | 104.21 | 35.09 |
| Separate map triangulation batch | 42 | 17.73 | 7.94 | 37.73 | 18.63 |
| KLT tracking | 120 | 2.68 | 2.29 | 5.79 | 3.36 |

Propagation and correction had the biggest improvements per call. KLT changed relatively little. Reducing image resolution or the number of features first would have sacrificed visual information while leaving the main measured cost in place.

Even after the change, a 35 ms visual update spans more than three IMU periods. The replay measured execution time, not lock wait. Instrumenting actual lock waits and message age is the next way to distinguish computation from queueing.

## 4. Repeat the experiment on another machine

Use a stationary recording first. Keep the camera settings, estimator parameters, power mode and background workload fixed. Save the input once so each configuration sees the same sensor events. The original bag contains camera images and is excluded from this documentation change.

### Inspect the live process

On Linux, select the estimator PID from the process list. The following commands use `sysstat` and sample for 15 seconds.

```bash
pgrep -af openvio_slam_node
read -rp "Estimator PID? " VIO_PID
pidstat -u -t -p "$VIO_PID" 1 15 &
mpstat 1 15
wait
```

Measure the incoming rate with `ros2 topic hz /imu` in the same ROS domain. Compare that with the difference in the estimator's cumulative IMU counters over the same interval. Repeat for images and record queue drops. An independent subscriber measures what it receives, while the estimator counters measure what reaches the filter's callback path.

### Change one variable per run

Set the OpenBLAS environment variable **before** Python imports NumPy. In a new estimator process, prefix the usual estimator-only command with `OPENBLAS_NUM_THREADS=1`. Keep its ROS parameters unchanged. Avoid launching a second publisher of the same odometry and transforms. Applying the setting to the entire launch would also affect other processes and weaken the comparison.

For a replay harness, select the OpenCV thread count explicitly and time the same preloaded events. This snippet illustrates the timing boundaries. Supply the event loop and callbacks from your harness.

```python
import time
import cv2

cv2.setNumThreads(1)  # Compare with 8 in a separate run.
for event in warmup_events:
    process(event)

wall_start = time.perf_counter()
cpu_start = time.process_time()
for event in measured_events:
    process(event)
cpu_seconds = time.process_time() - cpu_start
wall_seconds = time.perf_counter() - wall_start
print(wall_seconds, cpu_seconds)
```

1. Read `/camera_info`, `/imu` and `/image` from the bag in recorded order. Initialize the camera once and skip earlier events. Use an isolated ROS domain so replayed outputs cannot mix with live odometry.
2. Dispatch IMU messages to `_imu_callback`. For images, convert BGR to grayscale, rectify once and call `_process_frame` with the image timestamp. Use bag timestamps to separate warm-up and measurement intervals.
3. Wrap each method with `time.perf_counter()` and record individual durations. Clear samples after warm-up. Report the call count, mean and 95th percentile. Also compare final pose, covariance and accepted visual updates.
4. Run each configuration several times, alternate their order and report variation. Recheck the winning configuration live. A fast sequential replay can still miss deadlines with concurrent sensors.

## 5. What to optimize next

These are proposals. Their savings are **not included** in the measured thread-limit results.

| Candidate | Evidence and proposed experiment | Correctness check |
|---|---|---|
| [Covariance propagation](../../../openvio_slam/estimator/msckf.py#L97) | Only the IMU state evolves between images. Propagate the IMU and cross-covariance blocks and leave the camera-only block unchanged. | Compare the full covariance against the dense implementation at each step. |
| [Preintegration](../../../openvio_slam/ros/vio_node.py#L364) | Preintegration consumed 266 ms of the 1,147 ms spent in IMU callbacks during the first one/one replay. The current node integrates and resets the deltas without reading them. Measure a run with that unused work disabled. | Verify the active estimator and startup path consume no deltas and produce equivalent states. |
| [Zero-velocity corrections](../../../openvio_slam/estimator/msckf.py#L243) | A stationary velocity observation has three components. Test a low-rank update against the dense Joseph covariance update. | Check symmetry, positive semidefiniteness and agreement after repeated corrections. |
| [Map triangulation](../../../openvio_slam/ros/vio_node.py#L672) | The visualization pass consumed 333 ms in the same run. Investigate sharing geometric results with the filter. | Account for pose corrections, clone removal and different acceptance rules before reusing points. |
| [Shared lock](../../../openvio_slam/ros/vio_node.py#L488) | Measure lock hold time, wait time and measurement age. Test a timestamp-ordered estimator worker with lightweight subscribers. | Verify sample order, bounded queues and correct image-time poses under load. |

### Worked example — use the covariance structure

Let `I` denote the 15 inertial error coordinates and `C` the 72 camera coordinates. The transition for stored camera poses is the identity. For the current propagation model, the covariance update reduces to

```text
P_II_new = F P_II Fᵀ + Q
P_IC_new = F P_IC
P_CI_new = transpose(P_IC_new)
P_CC_new = P_CC
```

Here `F` is the 15 × 15 discrete IMU transition. Two dense 87 × 87 products require about `2 × 87³ = 1,317,006` scalar multiplications. The block version needs about `2 × 15³ + 15² × 72 = 22,950`. That is roughly 57 times fewer multiplications for this operation. Memory access, copying and library overhead determine the actual timing. Measure them before predicting an end-to-end improvement.

## 6. What remains uncertain

The original eight/eight replay ran once and each alternative ran twice. The final positions agreed to the printed precision. The dynamic initializer reported a fallback, the robot was stationary and zero-velocity updates were active. Matching endpoints under those conditions cannot establish trajectory accuracy, successful visual fusion or covariance consistency.

The next experiment should use a measured moving trajectory with turns, stops and sustained translation. Compare drift, accepted visual constraints, missed IMU samples, frame drops, latency percentiles and CPU-seconds per second of input. Repeat on the Raspberry Pi 5 before choosing its thread defaults. The laptop results cover local VIO only and establish no full-SLAM or Raspberry Pi performance figures.
