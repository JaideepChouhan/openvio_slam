# Benchmark guide

[IMU timing at 15 FPS](indoor15/imu-timing.md) follows individual IMU samples
through ROS replay and separates interpolation timeouts from camera queue losses.

[Heading drift and stationary odometry](indoor15/heading-and-stops.md) separates
local motion from map corrections and tests the result without board features.

[Mixed-depth pose correction](indoor15/mixed-depth.md) explains why the
39 cm run drifted and checks the fix against the same eleven recordings.

[January 2 regression check](indoor15/validation.md) covers eleven recordings, pose and depth errors, and battery and AC timing.

[Indoor15 targets](indoor15/profile.md) · [December 28](indoor15/dec-28.md) · [December 29](indoor15/dec-29.md) · [December 30](indoor15/dec-30.md) · [Pi budget](raspberry-pi/budget.md)

The [checkerboard geometry experiment](indoor15/geometry.md) compares the
same tracked pixels with estimated and independently fitted camera poses.
The [sideways scale replay](indoor15/sideways.md) measures disagreement
between optical flow and the IMU, with a repeatable tilt drift check.
The [measured object protocol](indoor15/objects.md) separates first and
revised depth estimates on a flat surface at a measured distance.
The [spatial selection replay](indoor15/spatial.md) compares three ways
to cover more of the image and documents the paced 15 FPS timing check.
The [low-contrast experiment](indoor15/texture.md) measures how much
of a printed face those points cover, alongside depth error and CPU cost.

## Replay a local recording

Source ROS and the workspace using the [setup guide](../getting-started/README.md).
Use a compatible ROS 2 MCAP bag directory containing `/imu`, `/image`
(packed BGR8) and `/camera_info`. The rig profile must match the recording.
The private phone recordings are not bundled. The small IMU-only fixture
has no camera and cannot substitute for a VIO recording.

```bash
cd ~/slam_ws/src/openvio_slam
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 OPENBLAS_NUM_THREADS=1
read -rp 'Absolute bag directory  ' BAG
OUT=$(mktemp -d)
args=("$BAG" --warmup-ms 250 --trace-map --slam-yaml config/indoor15.yaml
      --rig-yaml config/uno_phone_rig.yaml)
python3 tools/benchmark_vio.py "${args[@]}" "$OUT/base.npz"
python3 tools/benchmark_vio.py "${args[@]}" "$OUT/repeat.npz" --reference "$OUT/base.npz"
python3 tools/benchmarking/indoor_report.py "$OUT/base.npz"
```

For a fixed 8×6 inner-corner board with verified 23 mm squares, also run

```bash
python3 tools/calibrate_rig.py extract "$BAG" "$OUT/corners.npz" --square-mm 23
python3 tools/benchmarking/indoor_report.py "$OUT/base.npz" --cache "$OUT/corners.npz" --bag "$BAG"
python3 tools/benchmarking/metric_drift.py "$OUT/corners.npz" config/uno_phone_rig.yaml \
  "$OUT/base.npz" "$OUT/repeat.npz" --bag "$BAG" --motion
```

## Interpret the numbers

With a current `--trace-map` recording, `depth.pose_comparison` shows
initial, revised and checkerboard-pose errors on identical tracks. Older
traces lack the full observation history and still report first-view depth.

- Compare versions on identical image stamps and a fixed calibration. Use a fresh output directory for each trial.
- A replay starts with fresh state. The live estimator may carry earlier motion history. [Heading drift](../experiments/10-heading/drift.md) shows why that matters.
- Use `python3 tools/benchmarking/profile_pipeline.py --seconds 60 --interval 2 --odom` in the **live** domain to include the other running processes. 100% CPU equals one logical core. Measure the dashboard connection and recorder load consistently.
- Report accuracy only for scenes with a reference. Admission counts can include repeated surfaces. A larger map alone cannot establish scale accuracy.

![Published live errors versus a fresh replay on common image stamps](../assets/plots/indoor15-new-leads.png)
