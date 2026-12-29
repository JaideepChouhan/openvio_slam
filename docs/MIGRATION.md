# Repository migration log

Starting point [bb97a1a](https://github.com/JaideepChouhan/openvio_slam/tree/bb97a1a).
Use this snapshot for the exact paths in older notes. Each phase has
its own commit. The estimator, camera calibration and Indoor15 limits
are held fixed throughout this migration.

## Phase 1 · Separate source and generated output

Removed 302 of 503 tracked files from the index. These were colcon build,
install and log trees, Python caches and egg metadata. Local copies
remain available. The ignore rules also cover future local bags and
replay traces. Existing tracked reference data stays versioned.
History is intact, so the change reduces checkout clutter without
shrinking old Git objects.

The pre-migration check uses ROS 2 Jazzy, the recorded December 29
Indoor15 sideways run, the Uno/phone rig, one native math thread,
250 ms replay warmup and map tracing. No real serial port is needed.

## Phase 2 · Collect the learning material

Moved the 22 root reports and guides, five original design files and
seven figures into [the documentation library](README.md). The reference
checkout passed 237 Python tests. Its 72.92 s sideways replay produced
1,039 state samples and 1,172 map admissions with zero resets. The
recording and reference trace remain local.

## Phase 3 · Create a starting point

The [landing page](../README.md) links the [repository guide](GUIDE.md),
installation, live run, offline replay, architecture, math, wiring and
milestones. The previous README is available in the starting revision.
The external camera bridge dependency and inconsistent license metadata
are now explicit. No runtime behavior changed.

## Phase 4 · Group utilities and firmware

The [tool directory](../tools/README.md) lists the four stable commands
and six groups. Supporting commands now include the group in their
filesystem path. Existing flat Python imports still work. The sketch
moved to [firmware](../firmware/README.md) with its guard header.
The two files are byte-identical to the originals. Updated reports point
to current paths. Historical documents retain legacy command examples.

A clean staged checkout passed 237 Python tests, the Node phone scheduler,
both native firmware tests and 14 CLI help checks. No board was flashed.

## Phase 5 · Separate automatic and hardware tests

The [test guide](../tests/README.md) explains unit, integration, regression
and hardware checks. The two copies of the serial probe now share one
implementation. Importing the old tool path no longer opens the Uno.
The [workflow](../.github/workflows/ci.yml) builds on Jazzy, inspects launch
arguments and uses the same software checks as a local checkout.
It needs neither robot access nor private recordings.

## Phase 6 · Verify the installed package and compare recordings

Tracked root entries fell from 47 to 22. All 201 original source,
documentation, fixture and project files have a destination in the new
tree. The other 302 entries were generated output. Use the original
revision above to inspect previous versions, including any retired commands.

### Find a moved file

| Original location | Current location |
|---|---|
| `COMPUTATION_REPORT.md` and `OPTIMIZATION_LOG.md` | [Compute studies](experiments/01-compute) |
| `TIMESTAMP_SYNC.md` through `HEADING.md` | [Experiment index by question](README.md) |
| `INDOOR15.md` and the two live runs | [Indoor15 benchmark series](benchmarks/indoor15) |
| `PI_COMPUTE_BUDGET.md` | [Pi budget](benchmarks/raspberry-pi/budget.md) |
| `USER_GUIDE.md`, `SETUP_GUID.md` and original design notes | [Historical archive](archive) |
| `docs/*.png` | [Diagrams](assets/diagrams) and [plots](assets/plots) |
| `robot_controller/` | [Uno sketch and header](../firmware/robot_controller) |
| `tools/profile_pipeline.py` | [Pipeline profiler](../tools/benchmarking/profile_pipeline.py) |
| `tools/imu_capture.py` | [IMU recorder](../tools/recording/imu_capture.py) |
| `tools/imu_noise_calibration/` | [Calibration recordings and scripts](../tools/calibration/imu_noise_calibration) and [plotting programs](../tools/visualization) |
| `tests/test_protocol.py` and `tools/test_integration.sh` | [Manual hardware checks](../tests/hardware) |
| `tests/test_*.py` | [Test guide](../tests/README.md) |

Update local shell scripts that call a moved file by path. To look up
any other tracked rename, run `git diff --name-status -M bb97a1a HEAD`
from the repository root. The [tool guide](../tools/README.md) lists
commands with stable paths.

### Verification on the development laptop

A fresh ROS 2 Jazzy workspace built the package with `colcon build
--symlink-install --packages-select openvio_slam`. All three installed
executables matched their source files. Installed launch, configuration
and web assets matched too. Launch argument inspection passed. The
original and reorganized YAML files load to equal values. The Uno sketch
and guard header are byte-identical to the originals.

The [software suite](../tests/README.md) passed 238 Python tests, the
phone scheduler and the firmware simulations. The extra regression test
extracts 5,259 samples from the tracked IMU bag. It catches missing
fixtures and changes to the CSV schema without needing a physical port.

### Indoor15 replay comparison

We ran the same December 29 bags in the starting revision and the
reorganized checkout. Each run used the same rig, 250 ms warmup, map
tracing and one thread each for BLAS and OpenCV.

| Recording | Duration | Images | IMU samples | State samples | Feature decisions | Map admissions | Resets |
|---|---:|---:|---:|---:|---:|---:|---:|
| Sideways | 72.92 s | 1,088 | 7,265 | 1,039 | 6,055 | 1,172 | 0 |
| Forward | 72.96 s | 1,089 | 7,269 | 1,039 | 5,786 | 367 | 0 |

All 15 arrays in each pair of traces matched in name, shape, dtype and
value bytes, including state history, velocities, covariance, tracking
decisions and map observations. The sideways input had one unmatched
image at the IMU boundary in both versions. These checks test replay
equivalence. Live timing, pose accuracy against ground truth and Pi
performance require separate experiments. No motor, serial port or phone
connection was used during the migration.

To repeat the comparison, follow the [replay recipe](benchmarks/README.md)
in each checkout using the same local bag. Keep both output files and
substitute their paths below. Use this strict comparison on the same
machine and software environment.

```bash
python3 - before.npz after.npz <<'PY'
import sys
import numpy as np

with np.load(sys.argv[1]) as a, np.load(sys.argv[2]) as b:
    assert set(a.files) == set(b.files) and a.files
    for key in a.files:
        x, y = a[key], b[key]
        assert x.dtype == y.dtype and x.shape == y.shape, key
        assert x.tobytes() == y.tobytes(), key
    print(len(a.files), "identical arrays")
PY
```
