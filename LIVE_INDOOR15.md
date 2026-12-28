# Live Indoor15 benchmark after metric motion

December 28, 2026 · Dell Latitude 7490 · i7-8650U · ROS 2 Jazzy · [tested code](https://github.com/JaideepChouhan/openvio_slam/tree/1764d93)

## Test setup

The same Uno, fixed landscape phone and [measured rig](config/uno_phone_rig.yaml)
were used with motor power disabled and the laptop on AC. Phone v9 on
Developers Wi-Fi, 15 FPS selected. The relay reported 640×480 throughout
the image path with no canvas turn. The [Indoor15 profile](config/indoor15.yaml)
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
The [firmware](robot_controller/robot_controller.ino) and
[diagnostic format](SENSOR_GAPS.md) leave unread registers at FF. This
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

The [previous 15 FPS live test](INDOOR15.md) measured 161.59% stationary
and 141.94% lateral CPU. Lateral age p95 moved from 334 to 259 ms and
the fraction of camera stamps without a pose from 2.18% to 0.76%.
Different motion, competing workloads, capture lengths and clients make
these live runs unsuitable for attributing a CPU saving to one change.
