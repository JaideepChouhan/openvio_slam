# Repository guide

[Home](../README.md) · [First run](getting-started/README.md) · [All reports](README.md) · [Moved files](MIGRATION.md#find-a-moved-file) · [Verification](MIGRATION.md#indoor15-replay-comparison)

OpenVIO-SLAM is a single ROS 2 package. Build it from the workspace
directory. Run tests and utilities from the checkout root. The Python
package inside the checkout has the same name as the repository.

## What lives where

| Directory | Responsibility | First file to read |
|---|---|---|
| [openvio_slam](../openvio_slam) | Runtime estimator and math | [Frame processing](../openvio_slam/ros/vio_node.py) |
| [config](../config) | Runtime parameters and sensor calibration | [Indoor15](../config/indoor15.yaml) |
| [launch](../launch) | ROS processes, parameters, topics and static transforms | [Full launch](../launch/openvio_slam.launch.py) |
| [web_controller](../web_controller) | Laptop dashboard, manual controller and phone camera | [Dashboard server](../web_controller/web_controller_node.py) · [Phone](../web_controller/static/phone/index.html) |
| [firmware](../firmware/README.md) | Uno sensor and motor interface | [MPU recovery](../firmware/robot_controller/mpu_guard.h) |
| [tools](../tools) | Capture, calibration, replay, diagnostics and profiling | [Replay](../tools/benchmark_vio.py) |
| [tests](../tests) | Software checks, fixtures and hardware-only exercises | [Test guide](../tests/README.md) |
| [docs](README.md) | Guides, evidence and historical designs | [Roadmap](roadmap/README.md) |
| [resource](../resource) | ROS package index marker | [Package manifest](../package.xml) |

[package.xml](../package.xml) declares ROS dependencies and the
`ament_cmake` build. [CMakeLists.txt](../CMakeLists.txt) installs the
Python package, three executables, launch files, configuration and web
assets. [setup.py](../setup.py) and [setup.cfg](../setup.cfg) contain
Python packaging metadata. [requirements.txt](../requirements.txt)
covers Python libraries only. Build output belongs in the parent workspace.

## Inside the estimator

Follow a measurement in this order. The links point to source files.

1. [IMU](../openvio_slam/imu) maps device ticks to ROS time, buffers
   samples, checks initialization and integrates to each camera time.
   Start with [the timeline](../openvio_slam/imu/timeline.py).
2. [Frontend](../openvio_slam/frontend) rectifies images, bounds queue
   and feature work, detects ORB features and tracks with KLT.
3. [Constraints](../openvio_slam/constraints) decide when a velocity
   correction is justified. A stationary classification and permission
   to make a correction are separate decisions.
4. [Estimator](../openvio_slam/estimator) propagates the IMU state,
   maintains camera clones and applies MSCKF corrections. Compare
   [filter state](../openvio_slam/estimator/state.py) with the
   [metric output](../openvio_slam/estimator/metric_motion.py) when
   investigating a difference between replay and published odometry.
5. [Mapping](../openvio_slam/map) triangulates eligible observations.
   [ROS](../openvio_slam/ros) publishes poses, path and sparse points.
   [Utilities](../openvio_slam/utils) define rotation math and rig loading.

[Loop closure](../openvio_slam/loop_closure) and
[persistence](../openvio_slam/persistence) contain development code.
Their presence in the tree does not establish that the live launch
closes loops or reloads a map.

## Which configuration changes what?

| File | Use |
|---|---|
| [slam.yaml](../config/slam.yaml) | General launch default |
| [indoor15.yaml](../config/indoor15.yaml) | Fixed benchmark profile, 80 tracks, 12 clones and an 8,000-point display cap |
| [uno_phone_rig.yaml](../config/uno_phone_rig.yaml) | Measured intrinsics, distortion, camera-to-IMU transform and time offset for the tested mount |
| [extrinsic.yaml](../config/extrinsic.yaml) | Legacy extrinsic settings. Use the complete rig profile for Indoor15. |
| [IMU](../config/imu_loopback.xml) and [VIO](../config/vio_loopback.xml) transport files | Local middleware experiments |
| [RViz view](../config/openvio_slam.rviz) | Visualization settings |

## Common investigations

| Symptom | Check first | Next evidence |
|---|---|---|
| Phone says online but no pictures | Relay address, TLS and `/camera/image_raw/compressed` | [Bridge and topics](architecture/README.md) |
| Reset while stationary | Compare IMU header intervals with receipt intervals and diagnostics | [Reliability experiments](experiments/06-reliability/gaps.md) |
| Heading changes after stopping | Compare estimated gyro bias with measured rate | [Hold analysis](experiments/10-heading/drift.md) |
| High CPU or missing poses | Check thread counts, temperature, queue expiration and image stamps | [Compute study](experiments/01-compute/baseline.md) |
| Unstable depth | Check parallax, scale and camera mounting | [Metric motion](experiments/08-scale/motion.md) |

## Finding previous work

The [experiment index](README.md) links all original reports by topic.
The [benchmarks](benchmarks/README.md) separate live measurements from
replays. The [original tree](https://github.com/JaideepChouhan/openvio_slam/tree/bb97a1a)
and [previous README](https://github.com/JaideepChouhan/openvio_slam/blob/bb97a1a/README.md)
retain the paths used in old discussions. Use `git log --follow -- path/to/file`
to inspect a moved report. Data recorded on the laptop stays outside
the checkout unless it is an explicitly curated fixture.
