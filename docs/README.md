# OpenVIO-SLAM documentation

[**Repository guide**](GUIDE.md) · [Build and run](getting-started/README.md) · [Architecture](architecture/README.md) · [Math](mathematics/README.md) · [Benchmarks](benchmarks/README.md) · [Roadmap](roadmap/README.md)

[Project home](../README.md) · [Migration log](MIGRATION.md) · [Hardware protocol](hardware/protocol.md)

## Follow the experiments

The sequence below groups problems by subject. Each entry preserves
the original evidence, including unsuccessful trials. Run shell commands
from the repository root unless a report says otherwise.

| Stage | Question | Evidence |
|---|---|---|
| 01 | Where does the CPU time go? | [Initial investigation](experiments/01-compute/baseline.md) · [Optimizations](experiments/01-compute/optimizations.md) · [CPU cores and frame loss](experiments/01-compute/multicore.md) · [Slow frames and batching](experiments/01-compute/frame-latency.md) |
| 02 | Do the sensors agree on time? | [Clock alignment](experiments/02-timing/synchronization.md) |
| 03 | Are the visual corrections consistent? | [MSCKF checks](experiments/03-msckf/consistency.md) |
| 04 | How does the camera sit relative to the IMU? | [Rig calibration](experiments/04-rig/extrinsics.md) |
| 05 | How do we initialize at rest? | [IMU calibration](experiments/05-imu/calibration.md) |
| 06 | Did the sensor stall or did the host fall behind? | [Gaps](experiments/06-reliability/gaps.md) · [IMU-only tests](experiments/06-reliability/imu-only.md) · [Wiring](experiments/06-reliability/wiring.md) |
| 07 | Is the rig moving? | [Zero velocity](experiments/07-motion/zero-velocity.md) · [Visual velocity](experiments/07-motion/visual-velocity.md) |
| 08 | Can the system measure distance? | [Metric motion](experiments/08-scale/motion.md) · [Natural scenes](experiments/08-scale/natural-scenes.md) · [Position accuracy](experiments/08-scale/position.md) |
| 09 | What changes when frames drop? | [Selection and queues](experiments/09-frames/selection.md) |
| 10 | Why does heading drift after stopping? | [Gyro bias and replay results](experiments/10-heading/drift.md) · [Continuous 15 FPS run](experiments/10-heading/continuous.md) · [Live validation](benchmarks/indoor15/dec-30.md) · [Orientation and compute](experiments/10-heading/orientation.md) |
| 11 | Why did metric tracking drop during a turn? | [Scale evidence and fallback](experiments/11-turns/scale.md) · [Reacquisition and jumps](experiments/11-turns/reacquisition.md) |

## Compare runs

Start with the [Indoor15 profile and acceptance targets](benchmarks/indoor15/profile.md).
Compare the [December 28 baseline](benchmarks/indoor15/dec-28.md)
with the [December 29 wiring retest](benchmarks/indoor15/dec-29.md),
the [December 30 heading validation](benchmarks/indoor15/dec-30.md)
and the [December 31 measured room test](benchmarks/indoor15/room-stops.md).
The [scale recovery replay](benchmarks/indoor15/recovery.md) explains how
the output recovers after long pauses and where visual tracks fail.
The [triangulation replay](benchmarks/indoor15/triangulation.md) traces the
first 56 room points and the loss of some accurate forward depth samples.
The [checkerboard pose comparison](benchmarks/indoor15/geometry.md) separates
camera-pose error from the effect of tracking and triangulation.
The [sideways scale investigation](benchmarks/indoor15/sideways.md) shows how
tilt drift can inflate depth and how to measure the error from saved frames.
The [spatial selection benchmark](benchmarks/indoor15/spatial.md) checks
whether filling spare slots changes odometry or the 80-feature limit.
The [low-contrast follow-up](benchmarks/indoor15/texture.md) compares
weak corners with nearby strong patterns and measures coverage on each face.
The [Pi compute budget](benchmarks/raspberry-pi/budget.md) describes
the deployment target and the limits of laptop measurements.

## Earlier material

The [original design notes](archive/original-design), [setup guide](archive/setup-guide.md)
and [operator guide](archive/user-guide.md) provide historical context.
They may describe different wiring, commands or planned capabilities.
