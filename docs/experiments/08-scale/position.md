# Indoor15 · Camera position with corrected orientation

December 31, 2026 · [Baseline](https://github.com/JaideepChouhan/openvio_slam/tree/cf572d1) · [Estimator change](https://github.com/JaideepChouhan/openvio_slam/commit/026620a05e37b447052ec7c14bf89315f265c076) · [Previous orientation experiment](../10-heading/orientation.md)

**The December 30 camera position error fell from 4.20 to 1.68 cm RMS.**
The final error fell from 6.80 to 1.09 cm. All 4,709 output quaternions
matched the previous run exactly, keeping orientation RMS at 1.18°.
The largest instantaneous error still reached 10.36 cm during motion.

![Camera position error over time, including the sideways error that remained after the motion stopped](position.png)

## Why fixing orientation increased position error

For IMU position `p`, IMU-to-world rotation `R` and camera offset `a` in
IMU coordinates, the camera center is `c = p + R a`. The measured offset
in metres is `[-0.016, 0.050, 0.100]`. The old translation model subtracted
the offset using its internal gyro blend. The publisher then supplied a
different, visually corrected attitude. A consumer reconstructing the
camera center introduced the difference `(R_published − R_internal) a`.

On the December 30 trace this term reached **9.76 mm**. Keeping the original
body trajectory and reversing only that term reproduced the earlier 3.97 cm
RMS. This explains the increase to 4.20 cm. It leaves most of the original
drift unexplained. The long final hold had a 6.72 cm sideways error.
The new result has −0.76 cm along that axis. World-Y RMS fell from 3.86
to 1.04 cm.

### What the controlled experiments showed

We replayed the output model on cached observer steps, filter poses,
attitudes and accepted image transforms. Each row adds one change. Values
are camera position RMS in centimetres.

| Output model | Dec 30 continuous | Dec 29 continuous | Dec 29 sideways | Dec 29 forward |
|---|---:|---:|---:|---:|
| Earlier translation with corrected orientation | 4.20 | 2.96 | 2.67 | 3.67 |
| Consistent lever arm and optical axis | 3.16 | 3.29 | 2.72 | 3.59 |
| Also keep past scale through expiry-only changes | 3.39 | 3.11 | 2.41 | 3.59 |
| Also check displacement against the starting view | **1.68** | **1.57** | **2.41** | **3.59** |

The geometry change alone worsened one continuous run. There were two
additional sources of error.

- **Scale expiry could move the robot on paper.** When old observations
  expired, recomputing the fitted scale multiplied all accumulated flow
  by a different depth. On the short sideways run, around 56.7 s,
  the estimated depth changed from 0.586 to 0.462 m with no new admitted
  velocity change and an estimated speed of only 0.03 cm/s. Applying
  that change to 0.31 units of sideways displacement shifts the target
  by roughly 3.8 cm. The revised target accepts a scale at acquisition
  or when a new admitted change supports a fit. Ordinary expiry, conflict
  and fallback checks still run. Physical velocity retains the original
  observer scale.
- **Pairwise flow accumulates errors.** Small errors in removing rotation
  look like sideways motion. The previous long-lived reference corrected
  orientation while discarding translation information. A stable heading
  at rest could therefore coexist with a persistent position offset.

## Reusing the existing image match

[AttitudeAnchor](../../../openvio_slam/estimator/attitude_anchor.py) already
estimates a homography on the 320 × 240 reference view. For a front-facing
plane, normalize the calibrated homography by the mean singular value of
its first two columns. Let `h3` be the resulting third column, `n` the
reference optical axis in world coordinates, `C` the current camera-to-world
rotation, and `z` the current metric depth along the optical axis.

```text
fraction        = n − C h3
reference_depth = z (n · C[:,2]) / (1 − n · fraction)
displacement    = reference_depth × fraction
```

The first line removes rotation. The second converts the current optical
depth to the initial plane distance. This uses the observer's existing
scale estimate and assumes that both views see the same dominant plane.
The online estimator receives no board corners, ruler distances or
reference trajectory.

[MetricMotion](../../../openvio_slam/estimator/metric_motion.py) requires
an active metric fit outside continuation, agreement from the attitude
checks and two successive consistent position observations. Both depths
must lie within the configured 0.35–1.50 m range. The view directions
must have cosine at least 0.9 and travel must be within 35% of reference
depth. Reject offsets over 10 cm, check intervals over 0.5 s, changes
above 20% in reference depth or above 3 cm in inferred offset.

On acceptance the local origin and target move together. Each check
can change the alignment by at most 7.5 mm. The existing 5 cm/s bound
limits the combined correction reaching the published position. A
missing reference leaves ordinary odometry running. Reinitialization
clears the alignment. The adjustment never enters the MSCKF, its
covariance or measured velocity.

## Recorded comparisons

We used the [measured mount](../../../config/uno_phone_rig.yaml), 640 × 480
images, a 15 FPS ceiling, the same 100 Hz IMU and the same corrected camera
timestamps. The two continuous runs use the original live pose selection
and startup history. The shorter recordings start cold. We compare only
common checkerboard poses using one rigid alignment over the first 0.5 s,
without fitting scale. Final error uses the mean over the last 0.5 s.

| Recording | Common views | Camera RMS, cm | Final error, cm | Orientation RMS, unchanged | Applied position corrections |
|---|---:|---:|---:|---:|---:|
| Dec 30 continuous | 4,681 | 4.20 → 1.68 | 6.80 → 1.09 | 1.18° | 64 |
| Dec 29 continuous | 4,503 | 2.96 → 1.57 | 2.85 → 0.54 | 1.42° | 131 |
| Dec 29 sideways | 1,031 | 2.67 → 2.41 | 2.86 → 1.13 | 3.31° | 0 |
| Dec 29 forward | 1,037 | 3.67 → 3.59 | 4.26 → 4.14 | 2.70° | 0 |
| Dec 28 sideways | 1,517 | 4.98 → 1.56 | 6.98 → 1.61 | 1.35° | 58 |
| Dec 28 forward | 1,039 | 5.21 → 1.82 | 7.03 → 1.21 | 1.70° | 46 |

Five of six runs meet **both** 3 cm position targets. Four also meet
the 2° orientation target. Neither short December 29 clip provided a
pair of reliable metric matches to the initial view. The forward run
still fails. Lowering match thresholds could introduce false corrections
on repeated textures.

We checked 15,756 saved states across eight recordings, including two
room runs without ground truth. Every saved quaternion, world velocity,
bias, raw filter state, final covariance, feature decision, scale-active
flag, image timestamp and map count matched the baseline exactly.
The two room clips received 14 and 11 corrections. The largest body
steps stayed at 1.42 and 1.81 cm. Identical counts do not establish map
accuracy, since moving the camera changes world point coordinates.

The largest step on December 28 forward rose from 1.64 to 1.65 cm.
Velocity RMSE inferred from moving pose intervals rose from 1.682 to
1.694 cm/s there and from 1.840 to 1.842 cm/s on the sideways run.
The physical velocity stream stayed identical. This distinction matters
for controllers that estimate velocity by differencing published poses.

### What happens if we restore the five dropped images?

Using every recorded image inside the original December 30 pose interval
gave 4,714 outputs. On the same 4,681 scoring views, RMS improved from
**5.27 to 1.90 cm** and final error fell from **8.69 to 0.96 cm**.
Before and after the position change, the restored-frame run had identical
orientations at 1.235° RMS. Changing the image selection still changes
the trajectory. The improvement survives both selections.

### Dependence on the scene

For a separate sensitivity check we excluded the board plus an 11-pixel
margin from the fixed thumbnail's initial corner selection. The ordinary
rolling tracker still saw the full image. We replayed cached observer
steps and rectified images through both output models. December 30
position RMS fell from 4.22 to 2.05 cm and December 29 from 2.96 to
2.24 cm. Orientation stayed at 2.86° and 1.81° respectively for these
modified views. These are development recordings sharing one camera
with the scoring reference. A genuinely independent test requires a
measured route through a natural scene with changing depth.

## Computation and timing

The revised output uses the existing homography and a fixed number of
vectors and scalars. There is no extra optical flow pass, feature set,
keyframe or background worker. The 80 active feature and 12 clone limits
are unchanged. There are two complementary timing measurements.

- On 15,750 cached motion updates, alternating the order of four model
  variants, the previous output averaged 87.30 µs of thread CPU and the
  updated output averaged 89.92 µs. The test supplies cached rotations
  and homography data, excluding image processing.
- The full replay profiler measured the position check at **0.031 ms
  per frame** over 11,041 calls in seven recordings. This includes
  diagnostic counters and timing wrappers. The first continuous replay
  preceded the separate stage timer. The two measurements have different
  scopes and should not be added.

On the i7-8650U, single-thread OpenCV and BLAS, the updated offline
worker took 24.7–27.2 ms at p95 across runs. **3 of 15,750** published
frames exceeded 66.7 ms. The slowest took 122.2 ms, including 110.9 ms
of visual filter update CPU. Another took 81.8 ms with 60.7 ms inside
publication. The 85.0 ms December 30 outlier consumed 30.7 ms of thread
CPU. Neither low average CPU nor zero sync errors guarantee deadlines.

Power changed from AC to battery during the baseline trials. The previous
December 30 pass was on AC and the updated timed passes were on battery.
We avoid interpreting differences in whole-run CPU as a speedup. The
local harness paused between batches outside the per-frame timers to
control heat. The profiler measures IMU advance through pose publication,
excluding transport, JPEG decoding, queueing and dashboard work. These
are laptop replays. Sustained Raspberry Pi operation remains unverified.

## Reproduce the comparison

From the repository root in a sourced Jazzy workspace, use a local bag,
the matching checkerboard cache and the saved live image mask. The camera
and IMU mount must match the recorded rig. The [orientation report](../10-heading/orientation.md)
explains the timestamp selection. Use an unused ROS domain.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
out=$(mktemp -d)
sed 's/align_heading: true/align_heading: false/;s/confirm_stops: true/confirm_stops: false/;s/view_recovery: true/view_recovery: false/' config/indoor15.yaml > "$out/after.yaml"
sed 's/position_anchor: true/position_anchor: false/' "$out/after.yaml" > "$out/before.yaml"
for mode in before after
do
    python3 tools/benchmarking/profile_mapping.py "$BAG" "$out/$mode.npz" \
        --cv 1 --warmup-ms 250 --trace-map --rig-yaml config/uno_phone_rig.yaml \
        --slam-yaml "$out/$mode.yaml" --live-mask "$LIVE" --match-odom
done
python3 tools/benchmarking/metric_drift.py "$CORNERS" config/uno_phone_rig.yaml \
    "$out/before.npz" "$out/after.npz" --bag "$BAG" --motion
python3 - "$out/before.npz" "$out/after.npz" <<'PY'
import sys
import numpy as np
with np.load(sys.argv[1]) as a, np.load(sys.argv[2]) as b:
    for key in ('image_ns', 'filter_states', 'covariance', 'decisions',
                'metric_active', 'visual_mps', 'active_tracks', 'map_retained'):
        np.testing.assert_array_equal(a[key], b[key])
    np.testing.assert_array_equal(a['states'][:, 3:], b['states'][:, 3:])
PY
```

Omit both mask flags for cold clips. The profiler's `update` timer includes
the nested `attitude_anchor` and `position_anchor` stages. The regular
launch profile remains unchanged. The next accuracy test should measure
forward and return travel in a multi-depth scene where the initial view
leaves the frame, with an independent position reference.
