# Does a busy CPU core explain lost poses at 15 FPS?

December 30, 2026 · Indoor15 · i7-8650U on AC · ROS 2 Jazzy · estimator `510f9bb`

**Keep Linux scheduling automatic, with one OpenCV thread per VIO process
and one BLAS thread.** Revisit this on the Raspberry Pi with the same
recordings. Equal CPU bars are a poor goal. We want every usable camera
stamp to produce a pose on time, with enough CPU left for navigation.

## What ran at 100%?

There are two different clocks in these experiments.

* In [sequential replay](../../../tools/benchmark_vio.py), the next frame is
  available immediately. One thread ran at about 99–100% for consecutive
  one-second samples. Four OpenCV threads kept that thread busy and added
  three workers, each often at 30–40%. This is useful for offline throughput.
* In ROS replay at recording speed, the camera bridge, VIO and dashboard
  run in separate processes. The [image worker](../../../openvio_slam/ros/vio_node.py)
  consumes an ordered queue. Tracking uses the previous image, IMU propagation
  ends at the camera timestamp and the next filter update uses the preceding
  state. Assigning consecutive frames to independent workers would break those
  dependencies. OpenCV can parallelize parts of a single frame.

### Unpaced room replay

| VIO OpenCV threads | Replay loop wall s | Process CPU s | p95 image ms | State samples |
|---:|---:|---:|---:|---:|
| 1 | 9.72 | 9.69 | 17.98 | 919 |
| 4 | 7.74 | 16.10 | 14.74 | 919 |

The loop covered 69.37 s of recorded input after preparation. Four threads
cut elapsed time by 20% and used 66% more CPU seconds. All 15 saved arrays
matched exactly, including states, covariance, decisions and sparse map
observations. This equivalence applies to these sequential replays only.

### ROS replay at original speed

We used the first 32 seconds of [December 29 Room 1 and Sideways](../../benchmarks/indoor15/dec-29.md).
Each trial started a fresh filter. We scored the same interval from second
8 inclusive to 31 exclusive by raw camera stamp relative to the first bag
arrival. This excludes startup and the end of playback. Room 1 includes the
previous loss event and the start of motion. The camera delivered 13.97 Hz
in this window despite the 15 FPS setting. Sideways provides a second scene
at 15.00 Hz with checkerboard motion and triangulation.

A local test driver republished the recorded compressed images and IMU at
1× using MCAP arrival times, shifting all headers by one constant. We ran
the JPEG bridge, real VIO with mapping, and dashboard server with a loopback
WebSocket reader. CPU totals cover those three processes, including their
threads. The replay source, observer and client were excluded. USB, Wi-Fi,
phone relay, browser rendering, rosbridge and static transforms were outside
the test. The earlier seven-component live baseline had a different filter
history and system load.

This laptop has four physical cores. Logical CPUs 4–7 share cores with 0–3.
We changed affinity only for the trial processes. BLAS stayed at one thread.

| Policy | VIO CPUs | Bridge CPUs | Dashboard CPUs | VIO OpenCV threads |
|---|---|---|---|---:|
| Default | All | All | All | 1 |
| CV2 / CV4 | All | All | All | 2 / 4 |
| Split 4 | 0,1 | 2 | 3 | 2 |
| Split 3 | 0 | 1 | 2 | 1 |
| Shared 4 | 0–3 | 0–3 | 0–3 | 1 |
| Single CPU control | 0 | 0 | 0 | 1 |

CPU is the mean of one-second samples, with 100% equal to one logical CPU.
Worker CPU is part of VIO, which is part of total. Times are p95 in ms.
**Wait** is Linux runnable time waiting for CPU during frame service, from
`/proc/thread-self/schedstat`. **Service** spans dequeue through odometry
publication, including synchronization and wait. **Queue** precedes service.
**Age** is publication time minus corrected exposure time, including the
recorded input delay. Percentiles are measured independently.

| Scene and policy | Poses / frames | Total % | VIO % | Worker % | Wait | Service | Queue | Age |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Room, default | 321/321 | 96.6 | 53.6 | 29.9 | 3.1 | 58.6 | 18.3 | 218.8 |
| Room, CV4 | 321/321 | 141.7 | 91.6 | 33.1 | 6.4 | 76.5 | 24.5 | 225.0 |
| Room, split 4 | 321/321 | 100.3 | 59.8 | 28.7 | 4.8 | 66.0 | 19.7 | 212.8 |
| Room, CV2 | 321/321 | 106.0 | 62.4 | 28.8 | 1.4 | 70.2 | 32.0 | 228.7 |
| Room, default repeat | 321/321 | 91.7 | 50.7 | 29.1 | 1.6 | 57.4 | 26.3 | 221.4 |
| Room, single CPU | 321/321 | 58.4 | 32.0 | 18.7 | 20.5 | 40.1 | 14.8 | 225.7 |
| Room, split 3 | 321/321 | 85.8 | 47.6 | 26.8 | 18.1 | 55.0 | 19.6 | 214.3 |
| Room, shared 4 | 314/321 | 108.8 | 61.1 | 35.7 | 5.1 | 81.4 | 60.3 | 255.1 |
| Room, shared 4 repeat | 321/321 | 105.6 | 59.3 | 34.5 | 6.5 | 75.6 | 56.5 | 245.4 |
| Sideways, split 4 | 345/345 | 115.2 | 69.7 | 35.4 | 6.0 | 73.6 | 82.4 | 254.0 |
| Sideways, default | 345/345 | 93.9 | 53.3 | 31.3 | 5.6 | 49.7 | 24.0 | 172.2 |
| Sideways, split 3 | 345/345 | 82.1 | 46.1 | 27.2 | 10.7 | 45.4 | 19.7 | 173.2 |

[Per-second measurements](multicore.csv) include host load and worker CPU
IDs at publication. Frame counts use source seconds. Each CPU interval is
assigned to the second containing its midpoint. The table uses all frames
in each window to calculate p95. Averaging one-second p95s would give a
different number. The CPU package throttle counter did not increase
inside any scored window. One-second samples can miss shorter spikes.

### What the replay tells us

* The default room worker published on all eight logical CPUs over time.
  That is migration. A single worker only executes on one CPU at an instant.
  Its busiest one-second sample across the two runs was 48.4%. The room
  default used about 51–54% for VIO, 8–9% for the bridge and 33–34% for
  the dashboard.
* A 15 FPS period is 66.7 ms. On Sideways, 6 services exceeded that period
  by default and 24 with Split 4. The map skipped optional triangulation
  because of backlog 14 and 27 times respectively. All 345 stamps still
  got poses. A queue can absorb an isolated slow frame, with a cost in age.
* Split 3 merits another test. It used 82.1% versus 93.9% on Sideways
  (about 13% less) with near-identical pose age. It also used less CPU in
  the room. However, p95 scheduler wait rose to 18.1 ms in the room and
  10.7 ms on Sideways. Sideways skipped 18 optional triangulations for
  backlog versus 14 by default. One trial per scene is too little evidence
  for a permanent pinning policy.
* Single CPU had the lowest room CPU time and increased scheduler wait.
  CPU time is sensitive to clock frequency, cache locality and how much
  optional work executes. We did not fix frequency or isolate cores from
  the OS. Affinity limits where a process can run. It does not reserve
  those CPUs. These short trials cannot predict energy savings or prove
  one core is sufficient for all seven components.
* The runs used the same raw inputs within each scene. Startup timing and
  scheduling varied. The second room default first published around
  5.8 s instead of 3.9 s. Pose coverage counts matching timestamps only.
  It says nothing about metric accuracy or exact estimator history.

### How a stall becomes a missing pose

The original Room 1 recording had 11 missing poses in 0.85 s. Over the
corresponding log interval the worker recorded one overflow and ten
expirations. The laptop reached 90.4% whole-host CPU in a sample.
Camera metadata included four intermediate stamps in the 356 ms pose gap.
The original run lacked thread measurements. We cannot identify the
program responsible or establish that a saturated VIO thread caused it.

The first Shared 4 replay reproduced **the mechanism at other timestamps**.
All 321 frames reached the VIO callback. Seven expired before dequeue.
Two expired near second 15 and five near second 28. For example, just
before the first losses, three consecutive frames took 133, 170 and 108 ms
to service. Their worker CPU times were 90, 117 and 84 ms. Scheduler waits
were only 4.4, 4.8 and 1.0 ms. The same stamps took 34, 24 and 18 ms in the
first default run. Both slow stretches followed compressed frames arriving
close together. A processing burst and bunched input can consume the queue
budget even when the one-second CPU graph looks comfortable. The cause of
the increase in per-frame CPU time is still open. The Shared 4 repeat
delivered all 321 poses. Its first three affected stamps took 29, 42
and 28 ms. The same input stamps can therefore succeed on another run.

To separate backlog from CPU utilization, we ran one extra default room
trial and deliberately slept the image worker at the start of frame
processing. The ROS callbacks continued. Counts below cover each pause
until the next pause or the end of the scored window.

| Pause near second | Added delay ms | Overflow | Expired | Missing poses |
|---:|---:|---:|---:|---:|
| 10 | 100 | 0 | 0 | 0 |
| 15 | 300 | 0 | 1 | 1 |
| 20 | 500 | 1 | 2 | 3 |
| 26 | 700 | 6 | 3 | 9 |

This was a controlled stall, with no extra compute loop. All 321 images
and 2,291 IMU stamps reached their callbacks. We observed 308 matching
poses. [The six-frame queue](../../../openvio_slam/frontend/frame_queue.py)
can evict the oldest frame on overflow or expire old entries on dequeue.
The usual budget is 180 ms with bounded recovery grace. Different input
bursts give different results for the same pause. These counts apply only
to this trial. Enlarging the queue would also allow older poses through.

## How to check the next run

From the project root in a sourced ROS workspace, set `BAG` to a local
Indoor15 capture containing compressed camera frames and IMU messages.

```bash
for threads in 1 4; do
    OPENBLAS_NUM_THREADS=1 python3 tools/benchmark_vio.py \
        "$BAG" "/tmp/room-cv$threads.npz" --cv "$threads" \
        --warmup-ms 250 --trace-map --slam-yaml config/indoor15.yaml \
        --rig-yaml config/uno_phone_rig.yaml
done
```

For an already running pipeline with the standard node names, use the
[profiler](../../../tools/benchmarking/profile_pipeline.py) on the ROS host.

```bash
python3 tools/benchmarking/profile_pipeline.py --threads --odom \
    --seconds 60 --interval 1 > /tmp/indoor15-cpu.json
```

Compare `thread_samples` to timestamped VIO queue logs. The host array
includes unrelated programs. Each component's busiest thread has a PID,
a native thread ID and CPU percentage. Only threads present at both
boundaries enter that comparison. Check the missing component list.
A one-second average can hide a short stall. The profiler alone cannot
attribute an individual frame delay or measure a thread's scheduling wait.

For per-frame analysis we used temporary probes at image callback, queue
dequeue and odometry publish. Match by adding 45,764,903 ns to odometry
stamps. Track camera inputs, dequeues and outputs separately. A local
[queue stress tool](../../../tools/benchmarking/queue_stress.py) can test
worker pauses with predecoded images. It omits the bridge and dashboard,
so its CPU numbers cover a different workload.

On the Pi, first replay both scenes at 1× under automatic scheduling.
Include the intended dashboard and navigation load in a second pass.
Compare pose coverage, latency, queue losses, map work skipped, throttling
and CPU time per delivered pose. If scheduler wait grows during losses,
compare a shared CPU set with isolating optional services. If only frame
service grows, profile the expensive operation before adding threads.
