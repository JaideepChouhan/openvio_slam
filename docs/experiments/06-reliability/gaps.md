# Why stationary VIO lost its origin | 24 December 2026

## 1. Separate timestamp gaps from delayed delivery

A stationary robot still needs ordered measurements. A warning used to cover
three different cases. An IMU sample interval exceeded 50 ms, the 300-sample
IMU timeline overflowed, or the time between **accepted** camera frames
exceeded 500 ms. Each cleared the filter, path and map and restarted gravity
alignment. The USB publisher warns only after 150 ms without a valid packet.
That warning alone cannot explain where a gap started.

We recorded header time, wall time and monotonic receipt time for the phone
JPEG, decoded image, IMU and odometry. One live event had a **960 ms** header
gap on both image topics. The first JPEG took 1,110 ms to arrive after the
previous one. The decoded image arrived 37 ms later. VIO reset within 5 ms
of its arrival. The IMU continued near 100 Hz with no checksum errors.
Odometry went silent for **4,402 ms**. The camera gap was present upstream
of decoding. These logs cannot separate phone capture, network congestion
and relay delays before the JPEG topic.

We also saw 344 ms between IMU callbacks on the observer with just 10 ms
between consecutive sample timestamps. Late delivery can retain all the
measurements. Compare both clocks before changing a sensor threshold.

### Experiment A. Delay the consumer

Subscribe twice to the same live IMU with reliable KEEP_LAST queues. Stop
servicing those two subscriptions for a known interval, then compare
successive stamps over a shared span. This affects only the test process.

| Callback pause | Largest IMU interval, depth 10 | Largest IMU interval, depth 100 |
|---|---:|---:|
| 60 ms | 11.1 ms | 11.1 ms |
| 160 ms | 70.0 ms | 11.0 ms |
| 200 ms | 111.0 ms | 11.1 ms |
| 350 ms | 260.0 ms | 11.0 ms |

Values are maxima across two trials. At 100 Hz a 10-message history lasts
only about 100 ms. Even reliable transport can evict older unread samples.
VIO now requests 100 messages for its IMU subscription only. No camera queue
was enlarged. The timeline still requires both bounding IMU samples and
rejects the same physical gaps. Reset logs name the cause, duration and
counts. A subscriber gap alone cannot identify the physical device at fault.

A separate [benchmark instance](../../../tools/benchmarking/benchmark_gaps.py) listened to live
stationary sensors. It ran the image worker and estimator, suppressed test
pose, TF and map output, and paused only its own ROS executor. Each trial
allowed five seconds after resuming. The earlier code was from `8807a75`.

| 200 ms executor pause | Resets in 3 trials | Longest odometry pauses by trial |
|---|---:|---|
| Original | 3 | 3,398 / 3,446 / 3,586 ms |
| Deeper IMU history | 0 | 254 / 214 / 271 ms |

Run from the checkout root with ROS sourced, a live camera and a stationary
rig. A second estimator adds load. Use the same sensor settings each time.

```sh
OPENBLAS_NUM_THREADS=1 python3 tools/benchmarking/benchmark_gaps.py --pause-ms 200 --trials 3
```

## 2. Resume after a short camera interruption

The original 500 ms condition linked the lifetime of a feature track to
the lifetime of the entire inertial state. These have different needs.
Optical flow needs two images close in time. Inertial propagation needs
ordered samples covering the full interval. The following policy separates
them.

| Condition at the next accepted image | Action |
|---|---|
| IMU interval over 50 ms or history overwritten | Reset and report `imu_gap` or `imu_overflow` |
| No bounding IMU samples, late or out-of-order image | Reject the image without extrapolating |
| Image interval over 500 ms during initialization | Restart initialization |
| Initialized, IMU coverage intact, image interval over 500 ms through 1.5 s | Drop stale tracks and camera clones, propagate IMU, seed new tracks |
| Image interval beyond the configured limit | Reset and report `image_gap` |

The filtering equations still use every measured interval. Marginalizing all
camera clones leaves the top-left 15×15 block of the joint covariance. This
retains inertial uncertainty and all cross-correlations among the IMU
variables. Pose, velocity, biases, path, map and frame counters survive.
Old optical flow cannot justify zero velocity during the missing interval.
Odometry resumes at the return frame. This remains a camera-driven system
with no output while images are missing.

The 1.5 s default is an engineering limit chosen to cover the measured
0.96 s interruption with margin inside the roughly 3 s IMU history. It
does not guarantee acceptable drift on every device. Set the launch
argument `max_camera_coast_s:=0.5` to restore the previous camera limit.
A real IMU loss or overflow always takes priority.

### Experiment B. Keep the IMU and withhold images

We suppressed image callbacks for 920 ms in each trial. At about 25 Hz this
usually removes 23 frames. Timing is wall-clock based, so the actual interval
between accepted images varies. Each run used fresh live sensor data.

| Trial group | Resets | Longest odometry pauses by trial | Largest single position step by trial |
|---|---:|---|---|
| Original | 3/3 | 4,585 / 4,360 / 4,308 ms | Origin reset each time |
| Recovery enabled | 0/3 | 1,155 / 1,042 / 1,246 ms | 45.10 / 9.60 / 7.24 mm |
| Recovery after 12 s extra settling | 0/3 | 1,021 / 1,115 / 1,027 ms | 4.90 / 2.16 / 2.19 mm |

The original run lost its coordinate frame. A small step after resetting to
zero would be misleading. In the first recovery run, the three measured
camera intervals were 924, 966 and 1,251 ms. The larger initial position
step matters. A stationary system can still drift during IMU-only
propagation, especially before bias estimates settle. The extra settling
run is an observation from this rig, not a guaranteed error bound.

Two negative controls produced one reset each. Dropping IMU callbacks for
200 ms caused a 212.1 ms IMU gap. Withholding images for 1,700 ms yielded
a 1,562 ms accepted-image interval. The logs identified the correct
cause in both cases. The running robot estimator received unmodified
sensor streams throughout these experiments.

```sh
python3 tools/benchmarking/benchmark_gaps.py --camera-only --pause-ms 920
python3 tools/benchmarking/benchmark_gaps.py --camera-only --pause-ms 920 --settle-s 12
python3 tools/benchmarking/benchmark_gaps.py --imu-only --pause-ms 200 --trials 1
python3 tools/benchmarking/benchmark_gaps.py --camera-only --pause-ms 1700 --trials 1
python3 tools/diagnostics/trace_sensor_gaps.py --seconds 180
```

### Motion checks

The [regression tests](../../../tests/regression/test_gap_recovery.py) include a synthetic rig
with an initial x position of 3 m, velocity 1 m/s and yaw rate 0.2 rad/s.
After a 965 ms interruption the filter reached 3.965 m and 0.193 rad.
It ignored stale stationary evidence, preserved the inertial covariance
during clone removal and resumed tracking with matching frame numbers.

Replaying `turn_20261220_184732` with a 250 ms warm-up and zero time
correction yielded 1,034 synchronized images. Compared to the previous
implementation, timestamps and feature decisions matched. The maximum
absolute difference was zero for the 986 state samples and final covariance.

For a motion stress test, we picked the largest rotation over 14 image
intervals in that reference. We removed the 13 images with header
nanoseconds strictly between 1797772668220484130 and 1797772669197084228,
keeping every IMU sample. The reference rotated 60.61° in 976.6 ms.
All 1,021 remaining images synchronized with zero resets. On the first
return frame the estimate differed from full replay by 0.0107° and
0.30 mm. Across all 973 common states, the maximum differences were
0.0494° or less and 14.95 mm. This measures sensitivity to the missing
images. Both runs share the same IMU, camera calibration and initialization
fallback, so neither supplies independent ground truth.

### Live observation

The [passive observer](../../../tools/diagnostics/trace_sensor_gaps.py) compares source stamps
with monotonic callback spacing. It stores timestamps only. Its own queue
can also be delayed. Correlate its reports with the estimator log and USB
diagnostics before inferring losses.

In the six-minute baseline the observer saw 35,679 IMU samples with a
maximum stamp interval of 11.1 ms. The estimator reset twice. The first
was the 960 ms camera event above. During the ten seconds around the
second reset the observer saw 996 IMU samples while VIO counted 972.
The longest observer IMU stamp interval in that window was 11.1 ms.
This is consistent with local subscriber loss under load, which we
reproduced in experiment A. The original estimator had no per-cause log
to assign every earlier reset retrospectively.

After rebuilding and restarting only the estimator, the three-minute
stationary observation saw **zero origin resets**. The observer received
17,821 IMU samples at 99.61 Hz, 4,224 images at 23.53 Hz and 4,183 odometry
messages at 23.48 Hz. Each subscription joins separately. The largest IMU
callback delay between samples was 347.4 ms, while the maximum IMU stamp
interval was 11.1 ms. The maximum image stamp interval was 349.5 ms, below
the recovery threshold. Only the controlled trials and interrupted
recording exercised longer camera gaps on the new code.

Latency still varied under load. Odometry header age at receipt was
73.1 ms median and 246.1 ms P95, with a maximum callback interval of
683.2 ms. The earlier six-minute observation had 71.2 ms median and
191.0 ms P95. Background workloads differed and included test instances
and replay. These windows do not establish a long-term reset rate or a
latency improvement. Camera delivery and acceleration bias remain worth
measuring separately.

The package built successfully, the launch arguments were checked, and
96 software tests plus the JavaScript camera scheduler test passed in an
isolated checkout. The USB protocol test stayed excluded while the live
driver owned the port. No motor commands or firmware changes were needed.

## Motion-triggered IMU gaps | 26 December 2026

### Reproduce at the source boundary

During the [IMU holds](../05-imu/calibration.md), 69,400 messages covered
697.85 s. An independent subscriber recorded the ROS IMU header and
host arrival time for every message. The driver reconstructs headers from
the Uno millisecond clock, slewing the offset at most 0.1 ms per read.
The following table compares adjacent samples. The subscriber timestamps
are not wire-level measurements.

| Elapsed s | Header interval ms | Arrival interval ms | Gyro norm before gap, rad/s |
|---:|---:|---:|---:|
| 121.79 | 275.0 | 283.0 | 0.048 |
| 129.00 | 274.9 | 281.5 | 0.079 |
| 183.46 | 378.0 | 380.5 | 0.216 |
| 558.24 | 275.0 | 279.5 | 0.276 |

Each event coincided with a driver warning after 150 ms without a valid
packet. The packet checksum counter remained zero. The kernel log showed
no USB disconnect in this interval. The Uno clock kept advancing across
the gaps. In the first event just 173 packets arrived across 2,001 ms
of controller time. A late ROS reader with intact buffered packets would
still see consecutive controller sample times about 10 ms apart.

On 5efb3fb the operator repeated three supported lift and tilt cycles
with motor power off. A 40 s stationary lead-in was clean. During motion
one 275.0 ms gap appeared at 46.70 s (269.84 ms between arrivals).
VIO reset and had to wait for rest. Total 8,525 samples over 85.84 s,
peak angular speed 0.93 rad/s, 29.90 s over 0.05 rad/s.

### Why a brief failure can cost a quarter second

The original sketch called recover_mpu after **one** invalid sample.
That path stopped the motors, waited 100 ms, then used another 100 ms
and 50 ms in sensor setup. It also spent time on I²C, optional compass
setup and the next 10 ms sample period. Another failed probe added
another wait. This explains the size and clustering of the gaps. Nothing
in the old packet reported which transaction failed. We need fault
telemetry to distinguish an interrupted read from lost configuration.

Keep the 50 ms estimator gap threshold. Do not invent missing samples,
hold the last rate across a long outage or relax the motor interlock.

### Iteration 1 — one checked retry on the Uno

The updated firmware immediately stops both motors and discards stale
commands on a fault. After an 8 ms wait it verifies the device identity,
power, sample divider, filter settings and both ranges before taking a
fresh checked reading. A successful retry carries its own sample tick.
On a second failure, keep the full recovery path and allow VIO to reset.
No failed or repeated sample is sent. Normal data packets are unchanged.

The fault-only frame is 13 bytes. AA 56, failed sample tick (uint32 LE),
first reason, retry result, WHO_AM_I, power, gyro and accelerometer
configuration bytes, then XOR of bytes 2 through 11. Unread registers
default to FF. Retry zero means success. Wire errors 1–5 retain their
values, 6 means short read and 7 missing byte. Add 16 for configuration
transactions. Codes 32–35 mean wrong range, flat data, changed settings
and wrong identity respectively. The ROS driver reports cumulative
mpu_retry_ok, mpu_full_recovery, mpu_bad_events and mpu_last_fault in
/diagnostics. Fault records never advance the IMU clock.

The native harness runs the sketch against a fake bus. With no simulated
transfer time, an isolated address NACK gave an 18 ms sample interval.
Repeated NACKs and lost range configuration triggered full recovery. Tests
also check both PWM outputs, stale commands and gyro bias preservation.

```sh
g++ -std=c++11 -Wall -Wextra -Werror tests/integration/mpu_guard.cpp -o /tmp/guard
/tmp/guard
g++ -std=c++11 -Wall -Wextra -Werror -Itests/integration/fake_avr tests/integration/uno_recovery.cpp -o /tmp/uno
/tmp/uno
arduino-cli compile --fqbn arduino:avr:uno firmware/robot_controller
```

The Uno build went from 10,296 to 10,708 flash bytes and 500 to 510
bytes of static RAM. The old application matched the backed-up flash.
The bootloader's requested EEPROM dump was identical to the first 1,024
bytes of flash. It was invalid. A separate read-only sketch subsequently
returned three identical checksummed EEPROM reads, then the Uno application
was restored and verified. No EEPROM writes were requested. The local
backups are excluded from this repository.

The first trial ended after 43.39 s and 4,323 samples. The maximum interval
was 11.1 ms but only 5.13 s of motion was recorded, with zero retry events.
The kernel logged a CH341 USB disconnect at 09:33:20. This interrupted
trial cannot establish a fix for the earlier sensor gaps.

### Iteration 2 — stop runaway retries after a USB disconnect

The later USB disconnect revealed a separate laptop-side failure.
On Linux, querying pyserial's in_waiting can raise OSError when a port
disappears. The driver caught only the narrower SerialException. The
publisher process was replaced after unplugging. While the device was
missing each failed open created an additional repeating ROS timer.
Existing timers continued to run. The replacement process logged
1,285,388 failed opens in about 3 h 22 min. Its log occupied 370,191,993
bytes. The log alone does not establish what physically disconnected USB.

The driver now handles OS I/O failures and schedules one monotonic deadline
checked by the existing reader. On reopening it clears parser bytes and
starts a new sample clock. Retry cost stays bounded even if USB never
returns. Diagnostics continue to run while offline.

With ROS sourced, run `ROS_DOMAIN_ID=89 python3 tools/benchmarking/benchmark_imu_reconnect.py`
from the checkout root. The probe runs the real ROS executor with a
nonexistent port in a temporary directory. Compare the same harness on
6b8d441 and this revision. Use an isolated domain for the test.

| 18.5 s, three-second retry | Open attempts | Live timers | CPU s |
|---|---:|---:|---:|
| Before | 64 | 66 | 2.71 |
| After | 7 | 2 | 2.50 |

The first attempt is immediate. The change is about bounding resource use
over time. CPU seconds are single runs. A separate pseudo-terminal test
closes the simulated USB endpoint mid-packet, reconnects at a different
tick and checks for clean parsing with only two timers.

### Iteration 3 — motion trials after reconnecting the same Uno

The motor supply remained disabled. The phone streamed 640×480 images
at the 30 FPS setting. After visual startup, the operator repeated the
supported lifts and side tilts and then a second sequence including pitch.
No one deliberately disturbed the wiring. For each recording take the
first and last samples above 0.05 rad/s and include two seconds on
either side. Motion time counts samples above that threshold at nominal
100 Hz. Hand motions vary, so compare exposure as well as gap counts.

| Run | Window s | Motion s | Peak rad/s | IMU Hz | p99 ms | Max ms | Gaps >50 ms | VIO resets |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Original | 35.40 | 29.90 | 0.93 | 98.86 | 11.0 | 275.0 | 1 | 1 |
| Updated, side tilts | 27.92 | 18.84 | 0.83 | 99.63 | 11.0 | 11.1 | 0 | 0 |
| Updated, mixed tilts | 24.21 | 19.52 | 1.13 | 99.59 | 11.0 | 11.1 | 0 | 0 |

Both new trials had zero firmware retries and zero checksum errors.
We therefore cannot attribute their clean timing to the retry code.
The laptop had restarted and the physical USB port changed from 1-3 to
1-2 between sessions.

The independent [gap tracer](../../../tools/diagnostics/trace_sensor_gaps.py) observed up to
343.46 ms between IMU callbacks during its 48 s run. Header spacing
never exceeded 11.1 ms. The tracer saw 4,772 messages in order and
a 16.8 ms p95 sample age. The odometry callback interval reached
638.9 ms. A transport or scheduling delay still matters to real-time
control even if every IMU sample is eventually available. Separately,
while reconnecting the phone **before** the motion trials, image
consumption stalled and VIO reset on an IMU queue overflow. The passive
IMU recorder continued to see ordinary sample intervals during that event.

### Iteration 4 — controlled missed reads on the actual Uno

The ordinary runs did not exercise the retry path. To isolate its cost,
a temporary bench build removed motor command parsing and held PWM outputs
low. After testing that build with the native bus harness, we ran it on
the same stationary Uno with motor power disabled. At 12, 18, 24, 30, 36,
42, 48 and 54 seconds of controller uptime, skip exactly one scheduled MPU
read, delay 3 ms and simulate error 5. The first three events invoke the
old full recovery directly. The last five run the new checked retry.
Sensor probes, fresh reads, USB transmission, ROS timestamps and VIO are
real. This models a missed read and timeout cost, without disturbing the
physical bus. The shipping sketch has no scheduled faults.

| Response to the same injected failure | Measured IMU intervals, ms | Median ms | VIO resets |
|---|---|---:|---:|
| Immediate full reinitialization | 275.0, 275.0, 274.9 | 275 | 3 of 3 |
| Checked retry | 21.0, 22.0, 21.0, 21.0, 22.0 | 21 | 0 of 5 |

Median sample interval during a fault fell by **92.4%**. All five events
reported first=5 (injected), retry=0, who=70, power=01, gyro=18, accel=10
(register bytes in hex). No recovery event failed checksum validation.
The old path reproduced the characteristic 275 ms pause. A persistent
failure still needs full recovery. The original four events had no fault
codes, so neither the trigger nor the extra delay in the 378 ms case is
proven. An intermittent connector, supply problem or bus fault remains
possible. No physical wiring was changed as part of this experiment.

Both firmware changes intentionally interrupted the stream and reset VIO.
Those two restart intervals were outside the eight trials. The sample
checksum counter rose by one at firmware restoration and remained stable.
The normal 10,708-byte application was read-back verified and matched a
fresh build from Git. VIO initialized again. The next 3,621 samples ran
at 99.61 Hz with an 11.1 ms maximum interval. Both native C++ harnesses,
the phone scheduler and 117 Python tests passed. The serial protocol test
that opens the robot port was excluded.

### Diagnosing a future event

* A rising mpu_retry_ok with continuous VIO identifies a transient event
  that passed the retry checks. Record mpu_last_fault before another event.
* A rising mpu_full_recovery means the second check failed. Inspect the
  identity, power and range bytes. FF can mean an unread register.
* A kernel USB disconnect with no controller event requires checking the
  USB path separately. Check the driver connection and device name.
* If only callback intervals stretch, compare image, odometry and IMU
  header times with `python3 tools/diagnostics/trace_sensor_gaps.py --seconds 60`.
  A healthy stream can still arrive late. A queue overflow while images
  stall does not by itself imply a missing controller packet.

## Host latency | 26 December 2026

**Fast DDS paused during shared-memory discovery.** The earlier 343.46 ms
callback gap had continuous sensor timestamps. We reproduced that signature
on the stationary rig and traced the delay through the host. This is a
separate failure mode from the Uno recovery pauses above.

### Where the time went

On Ubuntu 24.04, ROS 2 Jazzy, rmw_fastrtps_cpp and Fast DDS 2.14.7,
we logged each message's header, DDS source and receipt timestamps,
callback time and publication sequence. In a 115 s run, consecutive IMU
samples 55122 and 55123 had 9.9 ms between headers and DDS source times,
341.7 ms between DDS receipts and 342.3 ms between callbacks. The late
sample spent 3.5 ms from header to DDS write, **331.8 ms inside the DDS
interval**, then 0.9 ms waiting for Python dispatch. The next DDS write
followed 336.7 ms later. Samples caught up in sequence.

A 10 ms poll of the IMU main thread's Linux schedstat showed no change
in CPU time, runnable wait or timeslices through the central 320 ms.
The cgroup had no CPU quota or throttling. Another run reached 347.0 ms
between callbacks. CPU contention can add jitter, but these observations
pointed to a blocked thread.

To isolate discovery, two 100 Hz reliable Imu publishers ran for 50 s on a
private test topic with one persistent reader and ten short-lived readers.
Both publishers ran under strace with syscall timing and stacks. On the
default path, reader matching called SharedMemTransport::send, then
push_discard and find_port. That thread requested a **333 ms sleep**
(measured 333.117 ms), overlapping a 353.43 ms publish cycle on the other
thread. With the shorter shared-memory check, the longest publish cycle was
49.39 ms and the 333 ms sleep disappeared. This reproduces the mechanism.
There was no stack trace of the original 343.46 ms event.

### Live comparison

We left the phone, dashboard, IMU and estimator running during each 54 s
window. The v9 phone requested 30 FPS at 640×480 and delivered about 25 FPS.
A persistent observer subscribed to IMU, odometry and diagnostics at depth
200. Five seconds in, we started ten more observers in succession for
2.7 s each to exercise discovery. The table uses the persistent observer
only. Some short-lived readers exited before discovery completed.

| Configuration | Max IMU DDS time | Max IMU callback gap | IMU age p99 | Max odometry callback gap | Odometry age p99 | IMU process CPU |
|---|---:|---:|---:|---:|---:|---:|
| Original | 327.3 ms | 73.9 ms | 29.2 ms | 351.2 ms | 248.8 ms | 16.65% |
| IMU publisher on loopback UDP | 318.7 ms | 329.9 ms | 26.6 ms | 368.6 ms | 251.3 ms | 17.71% |
| Also move timing observers to UDP | 81.2 ms | 95.0 ms | 25.3 ms | 242.7 ms | 298.8 ms | 19.25% |
| Also shorten VIO shared-memory check | 90.4 ms | 28.5 ms | 16.1 ms | 158.5 ms | 190.6 ms | 17.51% |

Age measures header to callback. DDS time includes blocking after the DDS
source timestamp. Callback gaps use a monotonic clock and omit the wait
for the first sample. A late batch can therefore have high age and short
gaps. The original joining readers saw up to 334.2 ms between IMU callbacks.
Observer configuration itself matters. Changing the publisher alone left
the reader vulnerable. The final configuration gave the best end-to-end
age and callback spacing, though the preceding trial had lower peak DDS time.

The persistent IMU observer saw 5,277 samples before and 5,102 after.
Neither stream showed sequence breaks. Both had 11.1 ms maximum header
spacing. Eight samples spent over 250 ms in DDS before, zero after.
The final VIO log showed no sensor-gap reset during the window. Restarting
the IMU driver and VIO between trials interrupted estimation and reset the
local origin. These single stationary runs establish neither a worst-case
bound nor accuracy in motion.

### What ships and how to check it

The [IMU profile](../../../config/imu_loopback.xml) sends small messages over UDPv4
on 127.0.0.1. The [VIO profile](../../../config/vio_loopback.xml) retains shared
memory for images and sets the port health check to 90 ms, down from the
installed 1,000 ms default. This setting does not impose a delivery deadline.
Both profiles restrict IP traffic to loopback. We verified loopback-only
IMU sockets. Setting FASTDDS_BUILTIN_TRANSPORTS alone still left shared
memory active on this Jazzy localhost setup.

[Profile selection](../../../openvio_slam/utils/local_transport.py) runs before ROS
initialization in these two executables and the tracer. It requires local
discovery (ROS_LOCALHOST_ONLY=1 or ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
on Jazzy with rmw_fastrtps_cpp. It preserves the ROS domain and skips
custom transport profiles, discovery servers and static peers. Rebuild
and source the workspace, then start the normal local pipeline. Check the
two transport profile messages at startup. For the original behavior set
OPENVIO_LOCAL_TRANSPORT=0 before starting both the pipeline and probes.

From the repository root with the same ROS domain as the running pipeline,
use this Bash check. The [tracer](../../../tools/diagnostics/trace_sensor_gaps.py) uses the
same subscriptions as the timing experiment. It retains timing data only.
The short probes may report missing topics during discovery.

```bash
export ROS_LOCALHOST_ONLY=1
logs=$(mktemp -d)
python3 tools/diagnostics/trace_sensor_gaps.py --timing-only --seconds 54 > "$logs/main" &
observer=$!
sleep 5
for i in {1..10}; do
    python3 tools/diagnostics/trace_sensor_gaps.py --timing-only --seconds 2.7 > "$logs/join-$i" || echo "Check join $i"
done
wait "$observer"
cat "$logs/main"
```

The stage breakdown assumes a shared system clock and DDS timestamp
support. Interpret sequence breaks per single publisher. A separate 12 s
smoke test measured 99.64 Hz IMU and 24.94 Hz odometry with no sequence
breaks. A 10 s image-inclusive check saw one raw image sequence break
at the observer and none on IMU or odometry. Copying images adds work.
The Python suite passed 130 tests and the phone scheduler check passed.
We excluded the serial protocol test that takes over the active USB port.

### Raspberry Pi decision

CPU here is process time divided by elapsed time, with one logical core
equal to 100%. The IMU process cost rose 0.86 percentage points. VIO used
56.9% of a core in the final run. There is no measured whole-system CPU
saving. Queue sizes, feature limits, estimator math and voxel settings
are unchanged. On the Pi, repeat the check under representative motion
and image load. Watch for dropped images or slow readers failing the
shorter health check. Use the opt-out for comparison. Residual odometry
latency remains measurable, so revisit it if it affects tracking on target.
