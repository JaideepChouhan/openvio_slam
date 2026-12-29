# Indoor15 after replacing the IMU leads

December 29, 2026 · Dell Latitude 7490 · i7-8650U · ROS 2 Jazzy

**Keep the 15 FPS ceiling.** The IMU passed this manual
test, including the scene change that interrupted the previous run.
Live camera position and attitude missed the [project targets](INDOOR15.md)
in both directions. The first room pass also missed the rate and latency
targets. The repeat met them. The estimator still needs work before a
motor-powered navigation trial.

## What changed

We replaced the five individual jumper leads for power, ground, SDA, SCL
and AD0 ground. The same Uno and IMU ran at 400 kHz I²C, 115200 baud USB
serial and a 100 Hz sample target. The [standalone test](IMU_WIRING.md)
had already passed with these leads. This test adds the full camera,
estimator, mapping and dashboard load.

The [December 28 baseline](LIVE_INDOOR15.md) used the same laptop on AC,
calibrated landscape phone, v9 page at 15 FPS, 640×480 frames, fixed
8×6 inner-corner checkerboard with 23 mm squares and motor power off.
The estimator, [Indoor15 limits](config/indoor15.yaml) and
[rig calibration](config/uno_phone_rig.yaml) are unchanged between
`1764d93` and [the retest revision](https://github.com/JaideepChouhan/openvio_slam/tree/587a67d).
We requested three manual out-and-back cycles per scene. The requested
6 cm sideways and 10 cm forward distances are instructions only.

The first launch exited before receiving images. We restarted ROS,
verified live odometry and began measurement after initialization.
The camera initially faced the room. The operator then pointed the
rig at the board, so the still test includes the estimator history of
that repositioning. There was no image recorder in the stationary window.
A separate observer logged IMU, camera metadata and pose stamps
across scene changes. Firmware counters came from ROS diagnostics.

## Stationary check

Over 60 seconds the observer received 5,977 IMU samples and 900 poses.
The longest IMU timestamp interval was 11.1 ms, though the observer
sometimes waited up to 333 ms between callbacks. A late batch can retain
regular acquisition times. Measure both intervals before blaming a wire.

Position stayed within 0.060 mm of the initial estimate. Orientation
changed by 7.82° in the same window, almost entirely about vertical
(−7.82°, about −0.130°/s). This is the rotation vector of the last
published attitude times the inverse first attitude, expressed in world
axes. A stable translation can hide a substantial heading error.

## Reliability through the room turn

On December 28 the IMU stalled between recordings, with 388 ms and
12.755 s gaps before intervention. A restart was needed. The three old
motion files by themselves would have looked healthy, with a maximum
11.1 ms IMU interval. This is why we kept the new observer running
between recordings.

* **61,366 consecutive ROS IMU samples over 616.0 s** averaged 99.615 Hz.
  The largest interval between mapped Uno timestamps was 11.1 ms.
  The observer's longest callback interval was 334.4 ms. There were no
  backward timestamps, gaps above 50 ms or VIO resets during this test.
* Across 314 diagnostic snapshots the accepted packet counter increased
  monotonically, ending at 66,494 since publisher startup. All checksum,
  retry, full recovery and malformed event counters remained zero.
  The diagnostics and timestamp observer started at different times.
* The serial publisher warned during the initial Uno startup. VIO then
  initialized once after 3.001 s of static data. There were five missing
  left brackets at startup. No firmware changes, motor commands or
  estimator tuning were involved. This one session cannot establish
  which old lead failed or how the circuit behaves under motor vibration.

### Motion recordings

Rates and gaps below use header times. Match camera metadata to odometry
after undoing the −45.764903 ms time offset. Count missing poses only
inside the odometry span. The rate columns compare the old and new recordings.

| Scene | IMU Hz | Camera Hz, old → new | Pose Hz, old → new | Missing poses, old → new | New max camera / pose gap (ms) |
|---|---:|---:|---:|---:|---:|
| Sideways | 99.62 | 15.00 → 15.00 | 14.89 → 14.99 | 12/1575 → 1/1094 | 92.7 / 156.4 |
| Forward | 99.62 | 15.00 → 14.99 | 14.86 → 14.99 | 10/1095 → 0/1093 | 119.3 / 119.3 |
| Room 1 | 99.61 | 14.03 → 13.98 | 13.96 → 13.82 | 5/1024 → 11/971 | 142.1 / 356.1 |
| Room 2 | 99.62 | 14.03 → 14.16 | 13.96 → 14.14 | 5/1024 → 2/1034 | 142.3 / 142.3 |

The first room recorder exited before triggering. Its replacement
recorded about 70 s, including motion from about 22 to 49 s by a
0.05 rad/s gyro threshold. The other clips lasted about 73 s each.
Room 1 started recording streams at slightly different times. Its bag
lacks metadata for 20 poses which the continuous observer matched.
Using the observer instead gives 11 missing poses out of 991.
All 11 missing stamps occurred in a single 0.85 s interval before
the hand motion. Four camera stamps fell inside the biggest pose gap.
At the same time, the worker counters rose by one overflow and ten
expirations and sampled whole-laptop CPU reached 90.4%. This supports
a processing backlog. The data cannot identify the competing process.
The largest room 2 pose gap contained no intermediate camera stamps.

At the last sampled log before closing the observers, the estimator
reported 9,528 frames, zero paced out, 22 expirations and two overflows
(about 0.25% worker loss cumulatively). It had 1,377 display points,
including repeated surfaces. Map size stayed at nine points throughout
the stationary check. Room endpoints were unmarked. The two live
position estimates ended 8.3 and 3.7 cm from their respective starts.
Actual return errors in the room are unknown.

## Computation with a dashboard connection

The profiler counted all seven component groups every two seconds.
100% CPU equals one laptop logical core. PSS apportions shared pages.
Header age includes the timestamp correction. The phone, browser,
OS, launcher, recorder and measurement processes are outside the totals.
The extra timestamp observer itself averaged 17.7% of one core over
its lifetime. The measurements include any contention it caused.

| Measure | Still 60 s | Sideways 40 s | Forward 60 s | Room 1 60 s | Room 2 60 s |
|---|---:|---:|---:|---:|---:|
| Mean CPU (%) | 132.64 | 128.00 | 136.95 | 141.32 | 128.88 |
| CPU p95 (%) | 171.60 | 175.14 | 165.67 | 189.36 | 165.02 |
| End PSS (MiB) | 382.83 | 381.49 | 383.22 | 382.97 | 385.10 |
| Odometry (Hz) | 15.01 | 15.01 | 15.00 | 13.84 | 14.12 |
| Age median / p95 (ms) | 123 / 217 | 121 / 211 | 122 / 197 | 129 / 254 | 123 / 221 |
| Package temp (°C) | 63–81 | 63–84 | 64–83 | 66–85 | 67–86 |
| VIO CPU (%) | 54.60 | 53.20 | 56.67 | 57.40 | 53.35 |
| Dashboard CPU (%) | 40.30 | 39.10 | 42.03 | 42.93 | 39.27 |
| IMU CPU (%) | 20.73 | 19.97 | 21.47 | 22.80 | 20.33 |
| Camera bridge CPU (%) | 8.52 | 8.32 | 8.92 | 9.33 | 8.18 |
| rosbridge CPU (%) | 6.10 | 5.28 | 5.62 | 6.37 | 5.60 |
| TLS relay CPU (%) | 2.18 | 1.90 | 2.03 | 2.23 | 1.95 |
| Static TF CPU (%) | 0.20 | 0.23 | 0.22 | 0.25 | 0.20 |

December 28 mean CPU was 142.91%, 145.57%, 139.56% and 129.84%
for still, sideways, forward and room. Header age p95 was 294, 259,
277 and 250 ms. This time all three board windows were lighter.
Room 1 was heavier and exceeded the 250 ms latency target at 253.63 ms.
Room 2 reached 220.99 ms. The package throttle counter stayed flat in
all measured windows. Peak sampled PSS was 387.62 MiB. Compressed payload
averaged 3.62, 3.55, 4.11 and 4.08 Mbit/s across the four clips.

Workload, client count, scene, host activity and recording timing
varied. These differences cannot establish a CPU benefit from rewiring.
The laptop data also cannot validate the 15-minute Raspberry Pi 5 budget.
Keep the current 80 tracks, 12 clones and 8,000 display point cap.

## Pose accuracy on the live outputs

We detected all 1,095 sideways and 1,094 forward checkerboards.
The [metric audit](tools/metric_drift.py) compares accepted board poses
against published odometry, including the rotating camera offset.
It uses one rigid alignment over the first half second, no fitted
scale and a final half-second mean error vector. The board reference
shares the camera and calibration with VIO, so it checks consistency
without independent motion capture.

| Motion | Poses | Position RMS, old → new | Final error, old → new | Attitude RMS, old → new | New pose / twist gain |
|---|---:|---:|---:|---:|---:|
| Sideways | 1,085 | 3.59 → 11.57 cm | 4.43 → 14.77 cm | 1.98 → 14.98° | 0.999 / 1.056 |
| Forward | 1,091 | 3.35 → 9.37 cm | 3.15 → 11.71 cm | 4.54 → 16.16° | 0.873 / 0.898 |

Both runs exceeded all three limits of 3 cm RMS, 3 cm final and 2°
attitude RMS. The sideways gain shows why getting short movements
roughly right does not guarantee a consistent return.

**Duration check.** The old sideways recording lasted 105 s. To compare
equal windows, find the first five consecutive board poses more than
15 mm from the median camera position in the first two seconds.
Start two seconds before that crossing and score 45 seconds with the
same alignment rule. Sideways RMS still rose from 3.94 to 10.67 cm
and 2.60 to 12.35°. Forward RMS rose from 3.63 to 8.63 cm and 3.34
to 12.06°. The motions and estimator histories differ. This comparison
does not show that the replacement wires caused worse estimation.
