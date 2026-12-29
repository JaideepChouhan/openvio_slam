# OpenVIO compute budget for Raspberry Pi deployment

**Keep the 100-message IMU history. Optimize optional work before reducing
visual constraints.** Two paired tests found no meaningful steady-state CPU
increase from the larger queue. The running estimator and the dashboard
server accounted for about 72% of measured robot-side CPU. The pipeline
still has occasional long delivery delays.

These are laptop measurements of revision `265607f` on a four-core,
eight-thread i7-8650U. The Pi 5 is the deployment target. Neither a core
count comparison nor a laptop replay can predict the Pi's deadline misses,
temperature or trajectory accuracy. The current Pi budget remains unverified.

## Live pipeline on 24 December 2026

We measured all eight robot-side processes with an active dashboard client,
a stationary rig, the phone set to 30 FPS, 640×480 images, 80 target features,
12 camera clones and one native thread per numerical pool in VIO. CPU time
includes all threads of each process. 100% means one logical CPU. Proportional
set size (PSS) apportions shared pages between users. It avoids counting
each shared library in full multiple times.

| Component | Mean CPU, % of one logical CPU | End PSS, MiB |
|---|---:|---:|
| VIO | 61.62 | 119.98 |
| Dashboard server | 42.08 | 71.47 |
| Serial IMU publisher | 19.05 | 42.37 |
| JPEG to ROS image bridge | 11.63 | 59.53 |
| ROS WebSocket bridge | 7.45 | 57.43 |
| Phone relay | 3.03 | 19.79 |
| Two static transforms | 0.15 | 25.78 |
| **Total** | **145.02** | **396.35** |

The first 60 s window used process counters only. P95 over 30 two-second
CPU samples was 173.1%. Rounded rows can differ slightly from the total.
These costs exclude the phone, the operator's browser, the monitor itself,
the launcher and unrelated OS activity. They cover the services planned
for the robot. The host's overall CPU use averaged 37.4% across eight
logical CPUs, including other applications.

| Separate 60 s windows | Mean CPU | Odom Hz | Median / P95 odometry age |
|---|---:|---:|---:|
| Additional JPEG, image, IMU, diagnostics and odometry reader | 149.43% | 21.33 | 74.6 / 277.9 ms |
| Additional odometry reader only | 153.35% | 24.43 | 66.8 / 217.2 ms |

The second row used about 393 MiB PSS. Age is the observer's wall clock
minus the header timestamp. It includes capture-clock uncertainty, network,
scheduling and processing. It cannot isolate filter runtime. A full raw image
subscriber can add significant copying and callback delay. These windows
had different workloads. For the lighter window, two estimator log snapshots
45 s apart showed 1,096 processed images and 19 queue drops, about 1.7% of
processed plus dropped images. This exceeds our [earlier laptop goal](../../experiments/01-compute/optimizations.md)
of less than 1%. Average throughput alone hides those spikes.

## What increasing the IMU queue costs

Two independent subscribers received the same live IMU messages. Each ran
the actual VIO IMU callback and drained its timeline every fourth sample.
The test measured ROS receive and callback CPU with no vision or filter
worker. We reversed process startup order in round two. Each normal window
lasted 30 s. A deliberate 200 ms pause affected only the probes and fell
outside the CPU measurement.

| Round | Depth | Messages | CPU | Longest sample interval after pause |
|---|---:|---:|---:|---:|
| 1 | 10 | 2,989 | 13.48% | 110.0 ms |
| 1 | 100 | 2,989 | 13.41% | 11.0 ms |
| 2 | 10 | 2,985 | 12.86% | 129.1 ms |
| 2 | 100 | 2,989 | 12.80% | 11.0 ms |

Mean CPU was 13.17% at depth 10 and 13.10% at depth 100. The differences
are too small to claim a speedup. The test receivers are separate processes.
Do not add their CPU to the live stack. The larger queue holds about one
second at 100 Hz. It never waits to fill before delivering samples. A delayed
consumer must still process its backlog. An indefinitely slow consumer will
eventually lose data at either depth.

The serialized IMU message measured 324 bytes. The 90 additional slots
can carry about 28.5 KiB more serialized payload. Middleware metadata,
allocation and alignment add overhead. Depth 100 had 101 and 115 KiB higher
process PSS in the two pairs. These differences include process variation.
The separate 300-sample timeline and the image queue did not grow. See the
[controlled reset experiments](../../experiments/06-reliability/gaps.md) for the effects on VIO.

## Where map density enters the budget

The stationary run produced zero map points. The current output is a sparse
XYZ point cloud. The estimator stores at most 50,000 float32 triples in a
ring, about 586 KiB of coordinate storage. There is no active voxel grid.
Reducing this capacity alone leaves the per-track geometric work unchanged.
The node schedules full cloud publication every 0.5 s while the YAML lists
1 Hz. At the cap that permits about 1.2 MB/s of raw coordinates before
message overhead. The dashboard reads only the count from the cloud.

We replayed the 72.99 s turn recording with 250 ms of warm-up and zero
timestamp shift. The replay took 18.55 s wall time and 18.22 CPU-seconds.
The instrumented calls below cover part of that work. They exclude
live transport, subscriber scheduling, the dashboard, and periodic cloud
publication. Thread times are measured directly, without subtracting
different runs.

| Stage | Calls | CPU-seconds on replay thread | P95 per call |
|---|---:|---:|---:|
| New feature extraction path | 985 | 3.66 | 9.91 ms |
| Advance to camera time | 1,034 | 3.41 | 6.58 ms |
| Track features | 985 | 2.67 | 5.78 ms |
| Triangulate and store | 618 | 1.57 | 7.92 ms |
| Publish pose and transform | 985 | 0.38 | 0.75 ms |

The mapper considered 4,609 tracks and retained 99 points. Triangulation
and storage consumed approximately 8.6% of replay CPU. The filter fused
52 tracks. These are different counters. The instrumented run matched
the prior replay's timestamps and feature decisions with zero maximum
absolute difference in state and covariance. A turn provides limited
translation. Neither this count nor the replay verifies 3D point accuracy.

## Recheck after restarting the laptop on 26 December

We brought up the installed ROS stack and v9 relay again with the same
mounting and 30 FPS selected. The phone reported 640×480 with no added
rotation. The live preview contained all 48 checkerboard corners. An
independent IMU probe measured 99.66 Hz and a maximum 11.1 ms sample
interval over 400 messages.

Repeating the paired IMU test for 20 s gave 1,992 samples in each process.
Depth 10 used 17.54% CPU and depth 100 used 17.44%. The 200 ms pause
produced maximum sample intervals of 120.3 and 11.0 ms, respectively.
This time the larger queue's process PSS was 62 KiB lower. The sign change
reinforces the uncertainty of attributing small process memory differences
to the queue.

The table below covers the same eight services as the first benchmark.
The server always ran. A passive WebSocket client consumed preview frames
and telemetry without sending any commands. Operator browser clients also
connected during the session. Varying phone throughput, local rendering
load, network delays and the reset make these operational observations
unsuitable for attributing an exact CPU saving to one preview.

| Dashboard clients | Duration | Mean CPU | P95 CPU | PSS | Odom Hz | Odom age median / P95 |
|---|---:|---:|---:|---:|---:|---:|
| None | 40 s | 138.1% | 171.2% | 373 MiB | 24.69 | 71 / 177 ms |
| Passive viewer, includes reset | 40 s | 144.0% | 204.7% | 380 MiB | 20.49 | 80 / 304 ms |
| Two browser clients and passive viewer | 40 s | 218.7% | 235.0% | 384 MiB | 24.80 | 91 / 213 ms |
| Two browser clients | 30 s | 213.9% | 231.5% | 386 MiB | 24.62 | 89 / 223 ms |

In the final two-client run VIO used 93.5% of one logical CPU,
the dashboard used 60.6% and the IMU publisher used 27.1%.
The maximum odometry timestamp interval was 85.6 ms.

One 1,797.8 ms interval between accepted camera frames exceeded the 1.5 s
recovery bound. The estimator reported `image_gap` and reinitialized. The
longest gap in odometry timestamps in that window was 5.21 s. This event
does not implicate the IMU queue. There was also a separate serial timeout
warning earlier in the session. The three-client repeat had a maximum
odometry stamp gap of 87 ms and no reset. VIO used 94.4% of one logical CPU
and the dashboard server used 64.0% in that repeat. The dashboard alone
still used 34.5% without viewers. Skipping JPEG encoding does not eliminate
ROS subscription and deserialization work.

## Deployment priorities

1. Preserve IMU continuity, estimator timing and quality gates. Check
   P95 odometry age, drops and resets alongside CPU. An empty map on a
   stationary rig is insufficient to qualify the target.
2. Measure the dashboard with and without raw image subscriptions. Test
   forwarding the existing JPEG when geometry matches and providing
   lightweight point counts. Keep the operator's controls responsive.
3. Limit optional map updates per frame and publish only changed data.
   For a future voxel map, select points with good parallax and low
   reprojection error, then limit redundant observations per spatial cell.
   Measure coverage, repeatability and pixel residuals per CPU-second.
   When the compute budget is tight, reduce preview and map work first.
4. Run the same tests on the actual Pi, with the browser on the operator's
   laptop. Compare 15 and 30 FPS caps on identical translating sequences,
   including stops, turns and high texture. Record sustained thermal behavior
   and compare against independent trajectory and depth references before
   choosing a voxel resolution. No on-device performance claim follows from
   the laptop numbers.

## Reproduce

Run from the checkout root with the ROS workspace sourced. Start with the
live system stationary. The CPU monitor discovers local processes by entry
point and reports missing components. Confirm the PIDs belong to one rig.
The queue probes never send robot commands. Run each test separately.

```sh
python3 tools/benchmarking/profile_pipeline.py --seconds 60
python3 tools/benchmarking/profile_pipeline.py --seconds 60 --odom
python3 tools/benchmarking/benchmark_imu_queue.py --seconds 30 --rounds 2
python3 tools/diagnostics/trace_sensor_gaps.py --seconds 60
```

Use an unused ROS domain for the isolated motion replay. Replace the bag path
with a recording containing /imu, /image and /camera_info. Run the replay
separately from live timing trials. The first command writes a reference
that the second checks with profiling enabled.

```sh
export ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1 OPENVIO_CV_THREADS=1
bag=../../turn_20261220_184732
out=$(mktemp -d)
python3 tools/benchmark_vio.py "$bag" "$out/ref.npz" --warmup-ms 250
python3 tools/benchmarking/profile_mapping.py "$bag" "$out/profile.npz" --warmup-ms 250 --reference "$out/ref.npz"
```

The staged snapshot passed 98 software tests and the phone scheduler test.
The hardware protocol test stayed excluded while the driver owned the USB
device. The audit changed no production rates, filters, queues or map limits.
