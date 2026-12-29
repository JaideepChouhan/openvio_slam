# Testing OpenVIO-SLAM

From a [built and sourced Jazzy workspace](../docs/getting-started/README.md),
run these commands in the Git checkout. Install `g++` and `nodejs` for
the C++ and JavaScript checks.

```bash
bash tests/check.sh
```

The [same suite runs on GitHub](../.github/workflows/ci.yml). It checks
relative Markdown links, runs pytest, exercises the phone frame scheduler
and compiles the MPU guard and Uno recovery simulations. A [recorded IMU test](regression/test_imu_fixture.py) reads 5,259 samples from the [bundled bag](../tools/calibration/imu_noise_calibration/imu_static_new). The simulated Uno
runs with and without the AD0 probe. Temporary executables are removed at exit.

| Scope | What it exercises | Focused command from the repository root |
|---|---|---|
| [Unit](unit) | Filter math, initialization, timing, geometry and motion | `python3 -m pytest -q tests/unit` |
| [Integration](integration) | ROS, pseudo-terminal reconnects, transport and camera handling | `python3 -m pytest -q tests/integration` |
| [Regression](regression) | Gaps, motion, metric drift, Indoor15 limits and report calculations | `python3 -m pytest -q tests/regression` |
| [Data](data) | Recorded static holds used by the calibration checks | `python3 -m pytest -q tests/unit/test_imu_holds.py` |

[Discovery rules](../pytest.ini) keep the [manual probes](hardware) out
of the automated suite. The serial probe opens a real port and may
reset the Uno. Stop the IMU publisher and disconnect motor power before a
manual serial test. The live stack check expects the robot services.
Neither belongs in CI. For comparisons on private camera bags, use the
[replay procedure](../docs/benchmarks/README.md).
