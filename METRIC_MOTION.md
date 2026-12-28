# Indoor15 motion and metric drift

## Where the motion went

The robot could end near its starting position simply by estimating too
little motion in both directions. Measure displacement during motion as
well as the final error. These tests use the [Indoor15](INDOOR15.md)
recordings and the IMU-anchored [frame-selection baseline](FRAME_SELECTION.md)
at `d539697`. Only the native clip was recorded at the 15 FPS setting.
Both older clips were paced down to 15 Hz. All use 250 ms warmup.

The 23 mm checkerboard gives an image-based reference. Use one startup
rigid alignment without fitting scale. Evaluate camera position over the
whole trace. Separately, transform the reference to the IMU origin using
the rotating lens offset. On timestamps shared by all compared traces,
take disjoint intervals ending at the first sample at least 0.7 s later.
Exclude gaps over 300 ms and reference speeds at or below 3 cm/s.
For each interval compute mean velocity from position change and separately
from the time integral of the reported velocity using right endpoints.
Gain is the sum of predicted and reference dot products divided by the
sum of squared reference speeds. One is ideal. Direction errors also
reduce gain, so pair this measure with vector RMSE.

| Input | Moving intervals | Pose gain | Velocity gain | Position RMS | Final | Attitude RMS |
|---|---:|---:|---:|---:|---:|---:|
| Native sideways | 17 | 0.297 | 0.326 | 7.16 cm | 7.25 cm | 1.63° |
| Older sideways | 24 | 0.425 | 0.456 | 4.06 cm | 4.04 cm | 3.29° |
| Forward and back | 31 | 0.313 | 0.210 | 22.36 cm | 26.11 cm | 1.51° |

The main failure is weak translation during real movement. On the forward
run, about 7.5 s after initialization, the reference camera had advanced
about 19 cm. The filter reported about 2 cm. During seconds 4–5, 32% of
physical IMU steps applied a zero-velocity prior despite no confirmed
stationary steps. Small per-frame flow near the optical axis can coexist
with substantial forward travel. At 100 Hz several velocity corrections
can use evidence from one image. The existing gyro-compensated flow and
specific-force observer reported velocity on a diagnostic topic. Neither
odometry nor the display cloud used its metric information.

### Controlled changes

Each row starts from the same filter and input stamps. Values are full
camera position RMS in cm.

| Change | Native | Sideways | Forward |
|---|---:|---:|---:|
| Unchanged | 7.16 | 4.06 | 22.36 |
| Suppress MSCKF feature corrections only | 7.29 | 3.61 | 23.08 |
| Lower the zero-velocity flow threshold from 1 to 0.5 px | 20.16 | 7.33 | 76.03 |
| Move observer calibration to the IMU, enable endpoint force and gravity conditioning together | 5.64 | 3.52 | 20.15 |

The motion deficit persists without feature corrections. Removing more
velocity constraints lets inertial error grow rapidly. The calibration
experiment changed three settings together and cannot distinguish them.
These results do not identify a single faulty Kalman equation. They
motivate testing the existing flow scale directly while preserving the
filter for comparison.

To repeat the audit, follow the [replay instructions](FRAME_SELECTION.md)
using the corresponding checkout and local recordings. Add `--trace-zupt`
to the replay. Use `--control no-visual` for the feature ablation. The
recordings and phone images stay local.

```bash
python3 tools/metric_drift.py "$CACHE" config/uno_phone_rig.yaml \
  baseline.npz candidate.npz --bag "$BAG" --motion
```
