# Utilities

[Repository guide](../docs/GUIDE.md) · [Replay recipe](../docs/benchmarks/README.md)

Run commands from the checkout root with ROS sourced. Four commonly
used commands retain their original paths.

| Task | Entry point |
|---|---|
| Serve the phone camera | [phone_relay.py](phone_relay.py) |
| Replay images and IMU | [benchmark_vio.py](benchmark_vio.py) |
| Extract checkerboards and fit the rig | [calibrate_rig.py](calibrate_rig.py) |
| Compare camera and gyro timestamps | [estimate_time_offset.py](estimate_time_offset.py) |

## Supporting scripts

| Folder | Examples |
|---|---|
| [recording](recording/) | [IMU byte capture](recording/imu_capture.py), [rig recorder](recording/rig_capture.py) |
| [calibration](calibration/) | [Fit IMU holds](calibration/fit_imu_holds.py), historical calibration programs, plots and fixtures |
| [diagnostics](diagnostics/) | [IMU health](diagnostics/imu_report.py), [stationary drift](diagnostics/hold_report.py), geometry and timing checks |
| [benchmarking](benchmarking/) | [Whole pipeline CPU](benchmarking/profile_pipeline.py), [heading audit](benchmarking/heading_audit.py), [metric errors](benchmarking/metric_drift.py), queue experiments |
| [visualization](visualization/) | Offline IMU plots using pandas and Matplotlib |
| [mapping](mapping/) | Offline vocabulary builder for development |

For example, use `python3 tools/diagnostics/imu_report.py --help`.
Flat imports such as `from tools.imu_report import decode` are supported
through [the tools package](__init__.py). The four entry points
above also accept `--help`. Scripts that access hardware are manual
operations. Never open a second serial reader while the publisher owns
the port.
