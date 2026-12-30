<div align="center">

# OpenVIO-SLAM

**Monocular visual–inertial odometry for a CPU-only robot**

ROS 2 Jazzy &nbsp; · &nbsp; Python &nbsp; · &nbsp; 640 × 480 &nbsp; · &nbsp; 15 FPS &nbsp; · &nbsp; Raspberry Pi 5 target

[**Start here**](docs/getting-started/README.md) &nbsp; / &nbsp; [Repository guide](docs/GUIDE.md) &nbsp; / &nbsp; [Experiments](docs/README.md) &nbsp; / &nbsp; [Benchmarks](docs/benchmarks/README.md) &nbsp; / &nbsp; [Roadmap](docs/roadmap/README.md)

</div>

A phone camera and a rigidly mounted IMU track how a robot moves through
a room. The project explores how much useful motion and sparse depth
information we can recover on a small CPU budget. The tracked robot is
our test platform. You can run the software checks without the robot.

![Indoor15 pipeline from camera and IMU to pose, path and sparse points](docs/assets/diagrams/vio-architecture.png)

## What works today

| Capability | Evidence |
|---|---|
| Camera and IMU | [December 29 run](docs/benchmarks/indoor15/dec-29.md) recorded **61,366 IMU samples over 616 s** at 99.615 Hz with no VIO reset. |
| Compute | The seven components averaged **1.42–1.43 laptop cores** across two [live windows](docs/benchmarks/indoor15/dec-30.md). [Pi 5 measurements](docs/benchmarks/raspberry-pi/budget.md) are pending. |
| Pose | The [December 30 live run](docs/benchmarks/indoor15/dec-30.md) measured 7.43 cm position RMS. [Scale and fallback fixes](docs/experiments/11-turns/reacquisition.md) brought it to **3.97 cm in replay**. Attitude RMS remained **4.37°**. Both miss the 3 cm and 2° targets. |
| Mapping | The current pipeline publishes a local sparse point cloud. Persistent mapping, loop closure and autonomous navigation remain integration milestones. |

## Try it without hardware

From the repository root in a [configured ROS 2 Jazzy environment](docs/getting-started/README.md), run the [software suite](tests/README.md).

```bash
source /opt/ros/jazzy/setup.bash
bash tests/check.sh
```

For the robot, start with the [wiring diagram](docs/hardware/README.md)
and [live run instructions](docs/getting-started/README.md). The live
camera bridge comes from the separate `slam_project` package.

## Choose a path

| I want to… | Start here |
|---|---|
| Trace a frame through the estimator | [Data flow and ROS topics](docs/architecture/README.md) |
| Understand a correction | [Mathematics and references](docs/mathematics/README.md) |
| Reproduce a result | [Indoor15 benchmark guide](docs/benchmarks/README.md) |
| Learn how we found a bottleneck | [Ten experiment topics](docs/README.md) |
| Find a moved file | [Repository guide](docs/GUIDE.md) · [Old and new paths](docs/MIGRATION.md#find-a-moved-file) |

The Uno publishes 43-byte packets with an XOR checksum. The serial node
handles timestamp wrap-around and reports a `DiagnosticArray` on
`/diagnostics`. The phone supplies JPEG images. Keep the mounting rigid
and use the same calibration for the relay and estimator.

---

[License file](LICENSE) · [Change history](CHANGELOG.md) · [Contributing](CONTRIBUTING.md)
