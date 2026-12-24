# Camera–IMU calibration and frame delivery

## 1. Verify what reaches VIO | 24 December 2026

The rigid transform maps optical coordinates into IMU coordinates. For a point,
`x_I = R_IC x_C + p_IC`, where `p_IC` is the optical center in IMU metres.
The installed [mount file](config/extrinsic.yaml) lists **zero calibration frames**.
Its identity rotation and (0.10, 0, 0.05) m are placeholders. Keep the old
[rotation experiment](TIMESTAMP_SYNC.md) separate from a metric transform.
The legacy hand–eye script supplies relative motions as poses and sets every
IMU translation to zero. Its saved translation is about 6.85 m long. A gyro
alone cannot recover general platform translation.

### Signal path and baseline

* Phone → HTTPS port 8443 `/phone/` → JPEG over WSS → local rosbridge on 9090
  → `slam_project` bridge → BGR8 `/image` + `/camera_info` → VIO.
  Camera output is 640×480 at JPEG quality 0.82. The phone clock uses low-RTT
  host probes. Browser presentation time can still lag exposure.
* USB serial at 115200 baud → Arduino sample clock → `/imu` at about 100 Hz.
  The launcher multiplies accelerations by 0.9405. Mean acceleration magnitude
  near 10 m/s² at rest merits a multi-orientation bias and scale check.
* [Estimator settings](config/slam.yaml) take precedence over the launcher's
  fallback values. The tracker targets 80 features, replenishes below 50,
  uses a 4×5 grid and keeps tracks of length ≥3. The filter retains 12 clones
  and assumes 0.5 px pixel noise. Planar constraints are off. The dashboard
  on 8080 with WebSocket 8765 caps its own preview at 10 FPS. With no viewers
  the dashboard now skips JPEG encoding entirely.
* `rig_fps15_20261224_102511` recorded the previous phone page while stationary.
  It contains 3,079 IMU samples and 400 decoded frames. All 400 have matching
  odometry stamps. Topic subscriptions start at slightly different times.
  Median frame spacing was 70.1 ms. Median / P95 age at recorder receipt was
  80.9 / 120.3 ms for images and 102.3 / 172.0 ms for odometry. This measures
  delivery relative to the source header. It excludes unknown exposure delay
  and says nothing about trajectory accuracy.

### Defects found and changes

1. A portrait source was scaled with the output dimensions before a 90° canvas
   rotation. For a 480×640 input the old draw left 80 black pixels per side,
   cropped top and bottom and distorted feature angles. Both December 20 turn
   bags and the new 15 FPS baseline show black side bands. The v8 phone page
   scales the unrotated source correctly. Recheck intrinsics after this change.
2. The phone now requests 30 Hz and uses fresh video callbacks with a fractional
   publish schedule, falling back to a timer when unavailable. Select 15, 20,
   24 or 30 live. Default remains 15. The phone logs source rate and network
   skips under load. The cap cannot force the sensor to deliver faster.
3. A host clock step of about +420 ms during the live session left the IMU
   behind the newly synchronized phone for tens of seconds. The mapper now
   detects wall-clock changes against monotonic time and rebases old anchors.
   A backward step suppresses overlapping stamps until time catches up. The phone
   discards obsolete offsets on a low-latency clock jump. Exclude clock steps
   from calibration runs. A genuine timeline gap still requires reinitialization.
4. The launcher used to pass `camera_time_offset_ms` to the IMU publisher.
   It now reaches the VIO consumer. Keep zero until the current capture mode
   has been measured. Never apply a correction at both ends.

### Repeat the data collection

With ROS sourced, the full stack running and the phone ONLINE, use a fresh
output directory outside git. The recorder uses raw serialized messages and
a short pre-trigger buffer. It never publishes control messages.

```sh
python3 tools/rig_capture.py ~/slam_ws/fps_trial --rate 0 --seconds 30
python3 tools/timing_report.py ~/slam_ws/fps_trial
node tests/phone_fps.js
python3 -m pytest -q tests/test_sync.py
```

The JavaScript test feeds an ideal 30 Hz source through the real scheduler
and checks 10, 15, 20, 24 and 30 FPS, backpressure, clock expiry and the
portrait draw dimensions. Real camera throughput must be measured separately.
Raw images, bags and host-specific connection details stay local.

## 2. Compare new delivery and reprocess the old bags

The v8 picture fills the canvas. `rig_v8_20261224_103350` contained 496
images, 494 matching odometry messages and 3,198 IMU samples. There were
no non-increasing stamps. The recorder joined the IMU topic later, so 458
images lie inside its recorded IMU span. This was a live delivery test, with
other jobs running on the laptop. It cannot isolate a single cause of jitter.

| Live recording | Median spacing | Image median / P95 age | Odom median / P95 age |
|---|---:|---:|---:|
| Previous phone page | 70.1 ms | 80.9 / 120.3 ms | 102.3 / 172.0 ms |
| v8 | 70.1 ms | 49.5 / 128.6 ms | 69.9 / 156.4 ms |

Median image age fell 39%. Image P95 rose 8.3 ms. Both observed streams
delivered roughly 14.2 FPS. The browser can select a cap above the actual
supply. A fast estimator cannot manufacture fresh frames. The phone's
source counter and congestion skips help distinguish those cases.

### Why we rejected an attractive shortcut

Assume that the old K described a full 4:3 image before the old canvas warp.
Then scale the first two rows about the image center by 0.75 and 4/3. This is
a testable assumption. It could be wrong if the original lens calibration
already included resampling or if the phone used another camera mode.

I ran both December 20 rotation bags with a 250 ms warm-up, a single native
thread per pool and three variants. Every column uses identical image pairs
and the same original ray-based reference per recording. The first column
uses the original turn-derived rotation, −47 ms and the placeholder lever arm.
The second changes only K. The third also refits orientation and time (−50 ms)
on the first run with that K. The repeat is independent.

| Rotation RMS, degrees | Prior experiment | Warp K | Warp K + refit |
|---|---:|---:|---:|
| turn_20261220_184732, 827 pairs | 0.938 | 0.981 | 0.966 |
| repeat_20261220_185113, 834 pairs | 0.489 | 0.582 | 0.564 |

The fixed reference itself depends on the original K. A second diagnostic,
the held-out gyro versus tracked-ray rate RMS after each fit, also worsened
from 0.244 to 0.300 rad/s on the first run and 0.093 to 0.130 on the repeat.
Fused tracks rose from 114 to 388 on the repeat with the warp alone.
More accepted tracks can coexist with worse alignment. These are internal
consistency tests without surveyed poses. No legacy correction is enabled.

To reproduce, start with the [rotation replay](MSCKF_CONSISTENCY.md).
Add `--portrait-v7` to `tools/benchmark_vio.py` for column two. For column
three also refit with `tools/estimate_time_offset.py --portrait-v7`, use
that R_IC with the same p_IC, and supply the fitted time via
`--camera-shift-ms`. Run `tools/rotation_report.py` on the three traces
together with the unchanged original fit and original K. Its optional
`--portrait-v7` changes the reference and is omitted for the table above.
