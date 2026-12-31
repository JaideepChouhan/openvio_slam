# ![OpenVIO-SLAM](docs/assets/diagrams/openvio-banner.svg)

**OpenVIO-SLAM aims to help a small robot navigate indoors without GPS or a
dedicated GPU.** We’re building toward real-time **simultaneous localization
and mapping (SLAM)** on a Raspberry Pi 5. With a phone camera and an inertial
measurement unit (IMU), the robot should be able to track its motion, build
a 3D map and recognize places it has visited.

[**Get started**](docs/getting-started/README.md) &nbsp; · &nbsp; [Repository guide](docs/GUIDE.md) &nbsp; · &nbsp; [Experiments](docs/README.md) &nbsp; · &nbsp; [Benchmarks](docs/benchmarks/README.md) &nbsp; · &nbsp; [Roadmap](docs/roadmap/README.md)

## Why it matters

Imagine a robot driving down a hallway, turning around and returning to the
same doorway. Small errors in heading and distance can add up until the
robot puts that doorway in two different places on its map.

The challenge is to catch those errors while leaving enough CPU time for
the robot to plan a route and control its motors. At **15 FPS**, a new
image arrives every **67 ms** on average. We test how much accuracy we can
get from a limited number of features before increasing the workload.

For students and builders working with modest hardware, the
[experiment log](docs/README.md) shows how to find bottlenecks, test fixes
on the same recordings and spot when a faster algorithm loses accuracy.

## What works today

The robot estimates its position and orientation and publishes a local
path and sparse 3D points. **Persistent maps, recognition of previously
visited places and autonomous driving are [future milestones](docs/roadmap/README.md).**
The current test platform uses a laptop and manual control.

| What we tested | What we measured |
|---|---|
| **Sensor reliability** | The [live wiring test](docs/benchmarks/indoor15/dec-29.md) recorded 61,366 IMU samples over 616 seconds at 99.6 Hz with no estimator reset. |
| **Position** | In a [replay of three round trips](docs/benchmarks/indoor15/recovery.md) between marks 10 cm apart, the root mean square (RMS) position error was **2.21 cm** across six stops. The final return error was **1.06 cm**. |
| **Sparse mapping** | The [same room replay](docs/benchmarks/indoor15/triangulation.md) produced **56 points**, up from zero. Their distances still need independent verification. |
| **Compute** | Seven components averaged **1.42–1.43 laptop CPU cores** in two [live tests](docs/benchmarks/indoor15/dec-30.md). [Raspberry Pi 5 testing](docs/benchmarks/raspberry-pi/budget.md) is pending. |

> **Where accuracy still falls short**<br>
> On the [forward checkerboard replay](docs/benchmarks/indoor15/triangulation.md),
> position error reached 3.59 cm RMS and orientation error reached 2.70° RMS.
> The [Indoor15 targets](docs/benchmarks/indoor15/profile.md) are 3 cm and 2°.

## How it works

The software tracks visual features across phone camera frames. The IMU measures
rotation and acceleration between images. Visual–inertial odometry (VIO)
combines those measurements to estimate motion. When the camera has moved
far enough, the mapper uses different views of the same feature to estimate
its 3D position.

**Indoor15** &nbsp; · &nbsp; ROS 2 Jazzy &nbsp; · &nbsp; Python &nbsp; · &nbsp; 640 × 480 at 15 FPS &nbsp; · &nbsp; 100 Hz IMU &nbsp; · &nbsp; Up to 80 active features

[![Indoor15 pipeline from camera and IMU to pose, path and sparse points](docs/assets/diagrams/vio-architecture.png)](docs/architecture/README.md)

## Try it without hardware

From the repository root in a [configured ROS 2 Jazzy environment](docs/getting-started/README.md), run the [software suite](tests/README.md).

```bash
source /opt/ros/jazzy/setup.bash
bash tests/check.sh
```

**Using the robot?** Start with the [wiring diagram](docs/hardware/README.md)
and [live run instructions](docs/getting-started/README.md). The live
camera bridge comes from the separate `slam_project` package.

<details>
<summary>Sensor connections and diagnostics</summary>

The Uno publishes 43-byte packets with an XOR checksum. The serial node
handles timestamp wrap-around and reports a `DiagnosticArray` on
`/diagnostics`. The phone supplies JPEG images. Keep the mounting rigid
and use the same calibration for the relay and estimator.

</details>

## Choose a path

| I want to… | Start here |
|---|---|
| Trace a frame through the estimator | [Data flow and ROS topics](docs/architecture/README.md) |
| Understand a correction | [Mathematics and references](docs/mathematics/README.md) |
| Reproduce a result | [Indoor15 benchmark guide](docs/benchmarks/README.md) |
| Learn how we found a bottleneck | [Experiment log](docs/README.md) |
| Find a moved file | [Repository guide](docs/GUIDE.md) · [Old and new paths](docs/MIGRATION.md#find-a-moved-file) |

---

[License file](LICENSE) · [Change history](CHANGELOG.md) · [Contributing](CONTRIBUTING.md)
