# Indoor15 regression check · January 2, 2027

The [follow-up experiment](mixed-depth.md) replays this set after changing
the reference plane fit. Results below preserve the original baseline.

**Keep 15 FPS and the 80-track limit.** Six of ten checkerboard recordings
met all three [pose targets](profile.md). The largest residual error was
7.95 cm at the end of the blue-box run. That same run reproduced the
error with plenty of processing time, so queue tuning alone cannot resolve it.

## Accuracy on the saved recordings

For the December 27 recording, 762 camera timestamps occur in both the
original saved trace and this replay. Position RMS fell from **4.77 to
1.60 cm**, final error from **5.09 to 1.54 cm** and attitude RMS from
**3.25° to 1.35°**. The profile and frame selection have changed since
then. These figures measure cumulative progress. On this bag, 0, 125
and 250 ms warmups produced identical current trace arrays.

The table scores each current trace on its own matched board timestamps.
Use the first 0.5 s for rigid alignment, keep metric scale fixed and
average the displacement error vector over the final 0.5 s. The limits
are 3 cm position RMS, 3 cm final error and 2° attitude RMS. The angle
covers all three axes. The board was visible to tracking. The last three
columns show sequential replay output rate, frame service time and sparse
point admissions, which can include repeated views of the same surface.

| Recording | RMS cm | End cm | RMS ° | Pose result or missed limits | Hz | p95 ms | Points |
|---|---:|---:|---:|---|---:|---:|---:|
| Dec 27 original | 1.59 | 1.54 | 1.35 | Pass | 14.98 | 30.6 | 1521 |
| Dec 28 sideways | 1.56 | 1.60 | 1.35 | Pass | 14.98 | 26.4 | 1447 |
| Dec 28 forward | 1.82 | 1.21 | 1.70 | Pass | 15.01 | 29.2 | 667 |
| Dec 29 sideways | 2.41 | 1.13 | 3.31 | angle | 14.99 | 28.9 | 1265 |
| Dec 29 forward | 3.59 | 4.14 | 2.70 | position, end, angle | 14.98 | 26.2 | 340 |
| Dec 29 continuous | 1.53 | 0.54 | 1.42 | Pass | 14.94 | 25.8 | 1855 |
| Dec 30 continuous | 1.67 | 1.09 | 1.18 | Pass | 14.98 | 23.7 | 1687 |
| Dec 31 measured room | — | — | — | Ruler only | 14.07 | 26.4 | 56 |
| Jan 1 blue 39 cm | 4.41 | 7.95 | 3.14 | position, end, angle | 15.00 | 29.3 | 954 |
| Jan 1 print 51 cm | 3.15 | 6.62 | 2.13 | position, end, angle | 14.99 | 26.5 | 975 |
| Jan 1 print 36 cm | 2.57 | 2.24 | 1.27 | Pass | 14.99 | 26.3 | 954 |

The independent [room route](room-stops.md) had **2.21 cm stop RMS** and
**1.06 cm final error** over three 10 cm round trips. No MSCKF updates
were accepted in this run. The ruler checks the stops only. It gives no
reference for continuous pose, orientation or depth.

The [low-contrast selection](texture.md) controls reproduced all saved
arrays for the room and three object runs. For the six December 28–30
runs, all non-map arrays matched the [earlier scale experiment](sideways.md).
Map admissions changed. The object results below use revised depths and
pool the movements in each recording.

| Object | Scored points | Occupied cells of 16 | Median absolute relative error | p90 |
|---|---:|---:|---:|---:|
| Blue 39 cm | 41 | 13 | 5.06% | 9.66% |
| Print 51 cm | 72 | 15 | 8.65% | 13.73% |
| Print 36 cm | 140 | 15 | 7.85% | 18.98% |

All three pooled results meet the 10% median and 20% p90 limits.
The [range protocol](objects.md) still requires separate passes per distance.
The 39 cm result illustrates why depth and pose need separate tests.

## Sensors and computation

The eleven raw bags contained 21,862 images and 149,024 IMU samples.
IMU rates were 99.60–99.62 Hz with an 11.1 ms maximum gap. Sequential
replay had zero resets and four images without a later IMU sample
available at processing time. Peak combined tracks stayed at 80 or below.
At least 99.5% of timed poses in each run had 15 or more primary tracks.
The first 60 seconds of both continuous board traces and the room trace
showed no growth in retained points.

Sequential replay used 16.23 ms of process CPU per sample on average.
Five of 21,086 timed outputs took over 66.67 ms. Running at camera cadence
changes the result. On the 39 cm bag, pacing preserved every saved array
on both runs, including the pose errors.

| Paced 39 cm run | CPU per sample | Service p95 | Over 66.67 ms | Maximum |
|---|---:|---:|---:|---:|
| Battery | 43.28 ms | 79.27 ms | 134 / 1,164 | 148.78 ms |
| AC | 26.51 ms | 44.87 ms | 1 / 1,164 | 79.74 ms |

Pacing processes late frames too. A separate ROS test replayed original
arrivals through the VIO worker with no artificial stall. Age includes
the camera time correction. The p95 targets are 50 ms for processing and
250 ms for pose age. The December 27 run covers only 51.2 s of poses.

| ROS replay | Poses | Worker drops | Age p95 | Maximum age | Longest pose gap |
|---|---:|---:|---:|---:|---:|
| Dec 27 battery | 765 | 4 | 320.9 ms | 546.3 ms | 286.7 ms |
| Dec 27 AC | 769 | 0 | 210.7 ms | 408.1 ms | 97.5 ms |
| Jan 1 blue 39 cm AC | 1,164 | 0 | 183.4 ms | 327.5 ms | 91.3 ms |

In the longer ROS run, all 1,164 camera timestamps between the first
and last poses were represented over 77.54 s at 15.00 Hz. Even with
zero drops, position RMS was 4.41 cm, final error 7.95 cm and attitude
RMS 3.14°. Next, check when the sideways estimate first diverges from
the board on this bag, using the 36 cm recording as a passing control.

The laptop restarted between the battery and AC sessions. Power,
temperature and background load could all affect timing. Each ROS
worker logged `ExternalShutdownException` when stopped after its source
had saved the trace. Shutdown handling needs a separate check.

## Scope and repeatability

Tested January 1–2 on an i7-8650U laptop with ROS 2 Jazzy, base commit
`9f42138`. The working copy included local calibration and replay tool
edits. The optional extra frame limit was left unset. The [automated
suite](../../../tests/README.md) passed on the working copy (336 Python
tests) and clean revision (334), including the phone scheduler, firmware
simulations and link checks. The ROS package build and launch argument
check passed. A simulated missing serial port produced seven
connection attempts over 18.5 s.

For the [local replay procedure](../README.md), use
`tools/benchmarking/profile_mapping.py` with `--trace-map --cv 1`,
one BLAS thread, the Indoor15 and Uno rig YAML files and 250 ms warmup.
Match the recorded odometry frame set for both continuous board runs and
the room route with `--match-odom --live-mask`. Add `--pace-15fps` for
the paced check. For ROS timing, use `tools/benchmarking/queue_stress.py`
in a dedicated domain with `worker --stall-ms 0` and the corresponding
`source` replay. Compare exact stamps with `metric_drift.errors`.

These tests cover recorded inputs, estimator and ROS queue behavior.
Live phone transport, physical wiring, the complete seven-service load
and the Raspberry Pi 5 resource budget remain outside this run.
