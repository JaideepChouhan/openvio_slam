# Indoor15 · Which camera positions support a 3D point?

December 31, 2026 · [Previous replay](recovery.md) · [Acceptance targets](profile.md) · [Baseline code](https://github.com/JaideepChouhan/openvio_slam/tree/cadb6a0)

**The updated mapper produced 56 room points with unchanged poses.**
The sideways checkerboard depth error improved while the forward result
worsened. The filter still fused zero room tracks. Hold at 15 FPS.

## Why the room produced no map

The measured route contains three 10 cm out-and-back movements with long
pauses. A forward movement creates little angular change near the optical
axis. Even at the image edges a feature rarely sees the full 10 cm trip.
A 12-image track at 15 FPS spans about 0.73 seconds. The filter evaluates
retired tracks before it creates the latest clone, so a full track usually
has only 11 cloned views at that instant.

We replayed the same 3,291 output timestamps and inspected each retired
track. For each pair of rectified rays we rotated their unit vectors into
world axes using the corresponding camera rotations. The largest angle per
track had a median of **0.031°**, p90 of **0.326°** and p99 of **1.259°**.
Only 49 of 21,430 reached 2°. Their median camera separation at the widest
angle was **0.94 mm**. Of these, 32 retired in the first 284 frames,
before the measured trip. The robot cannot supply a useful stereo baseline
by standing still. Feature mismatches and attitude errors can both produce
apparent parallax.

For two perfect rays at angle θ, with ranges a and b and center separation B,

```text
B² = (a − b)² + 4ab sin²(θ/2)
min(a, b) ≤ B / (2 sin(θ/2))
```

For 32 of the 49 pairs this upper bound was below 10 cm. This diagnostic
assumes exact measurements. It cannot identify which camera pose or feature
was wrong. The actual multi-view solve put 31 points behind a camera and
the remaining 18 within 10 cm of one camera. **Zero tracks reached the
Kalman innovation test.** The [earlier angle sweep](recovery.md) showed why
simply lowering the threshold needs independent depth validation.

## Controlled comparisons

We saved each batch of observations and camera poses outside the repository.
The following diagnostic used identical room tracks, with at least three
matching poses. The last column applies a 3-pixel normalized error limit
(3/518) across every view after the 10 cm check. It is separate from the
filter's statistical gate and the complete display admission test.

| Camera poses used in the solve | ≥2° | Positive in all views | ≥10 cm in all views | Reprojection |
|---|---:|---:|---:|---:|
| Original pre-update clones | 49 | 18 | 0 | 0 |
| Include current raw camera, retain 12 poses | 52 | 19 | 0 | 0 |
| Original short display window | 52 | 25 | 0 | 0 |
| Published body poses transformed to camera centers | 55 | 38 | 23 | 0 |

The room had zero visual updates, so the current raw pose could be used to
test the extra observation without changing the filter history. We kept
the filter order. Replaying the published poses directly also failed.
Changes in alignment and estimates of past position can create apparent
motion between two published poses.

## Changes to the display mapper

The original output could recover a metric scale while the display mapper
still took **relative** translations from the raw filter clones.
Aligning their newest pose with odometry moves the entire window rigidly.
That operation preserves every incorrect distance between older poses.

1. **Use one motion source per short window.** During both direct metric
   tracking and recovery, accumulate the observer's unscaled camera steps
   and gyro orientations. Clear the window at a source change. Apply one
   current scale and rigid alignment to all its views, ending at the published
   IMU position plus the rotated camera lever arm. In the recovery profile,
   pause new map points in unsupported fallback. Continue publishing poses.
2. **Use wider baselines without growing the filter.** The existing fixed
   thumbnail already has bidirectional flow matches every 300 ms or more.
   Keep their original corner IDs through dropped and reordered matches.
   Use the fixed view and three recent observations with the same IDs. The
   three observations expire after 15 seconds, while the original thumbnail
   persists until reseeding or reset. Reuse only fresh, supported matches.
   Skip new observations when the image queue is busy or a zero-velocity
   update is active.
3. **Reject uncertain geometry.** Require separation in both the published
   camera centers and the scaled matched displacements. The minimum is
   2 × 0.35 m × sin(1°), about 12.2 mm. Reject a disagreement over 3 cm
   between the estimated current camera center and its fixed-view prediction.
   This is a local consistency check. Both estimates use some of the same
   pixels. Scale all matched displacements by one current reference depth
   and translate the bundle to the newest camera center before solving DLT.

Each new point must still have four views, at least 2° between its first and
last measured rays, depth from 0.35 to 1.50 m in every camera and at most
3 pixels of reprojection error in every view. The fixed-view path can emit
each reference ID once, up to 80 per reference. This does not deduplicate
physical landmarks across the two paths. The display ring still holds at
most 8,000 points. There is no extra image pyramid, descriptor search, clone
or Kalman update. The profile can disable the extra matches with
`map.reference_tracks: false` while retaining the corrected short window.

## Results on the saved recordings

[Implementation and tests](https://github.com/JaideepChouhan/openvio_slam/commit/14426c0).
We replayed the continuous December 31 room sequence with the live timestamp
mask, then the December 29 forward and sideways checkerboard clips from
cold starts. All runs used the 15 FPS Indoor15 profile, 640 × 480 images,
the calibrated rig, one OpenCV worker and one BLAS worker. No new live
motion was recorded.

| Recording | Map points before → after | MSCKF tracks fused, both | Position error, both | Final error, both | Attitude RMS, both |
|---|---:|---:|---:|---:|---:|
| Room, three 10 cm round trips | 0 → 56 | 0 | 2.21 cm | 1.06 cm | unavailable |
| Board, sideways | 1,172 → 1,062 | 1,069 | 2.41 cm | 1.13 cm | 3.31° |
| Board, forward | 367 → 318 | 491 | 3.59 cm | 4.14 cm | 2.70° |

The room error is 3D RMSE at six measured stops. The board errors use
camera trajectories from the measured checkerboard. Pose timestamps, output
poses, raw states, final covariance, velocity samples and feature decisions
were identical before and after on all three recordings. Only map arrays
changed. This improves display geometry and leaves the room MSCKF without
an independent visual update.

The room contributed 40 reference points and 16 recovered short-window
points. First-view estimated optical depth had p10, median and p90 of
1.03, 1.21 and 1.44 m. **The room has no landmark depth reference.**
These are estimates from correlated observations, unsuitable for verifying
obstacle distance. There was no growth in the initial minute or in any
of the seven scored two-second holds. This check only covers those intervals.
The fixed reference added points at 102.86 and 151.64 seconds, close to
the ends of movements. Independent motion labels outside the scored holds
are unavailable.

### Accuracy versus coverage

We used the known 23 mm square pitch on the 8 × 6 inner-corner target.
For each point, intersect its first rectified ray with the board plane at
the **same image timestamp** and score only intersections within the inner
corner rectangle. Errors are absolute depth differences divided by the
reference optical depth. The board pose comes from the same images, so it
is a geometric check with shared camera calibration. External motion
capture was unavailable.

| Recording | Scored before → after | Median error | p90 error | Removed subset, median |
|---|---:|---:|---:|---:|
| Sideways | 360 → 331 | 6.99% → 6.61% | 30.72% → 21.25% | 46.58% |
| Forward | 66 → 52 | 11.15% → 12.66% | 19.80% → 20.57% | 7.78% |

Both new board sets are exact subsets of the originals, including pixel,
timestamp, depth and view count. The changes in error come from selection.
The fallback restriction excluded 29 poor sideways samples and 14 good
forward samples in the scored region. Without independent evidence of scale,
the mapper now abstains in both cases. Neither clip meets both the 10%
median and 20% p90 targets. Pooling a clip also cannot establish the required
coverage on each pass and distance band.

### Laptop cost

| Replay | Process CPU ms per output before → after | Frame service p95 ms | Frames over 66.7 ms |
|---|---:|---:|---:|
| Room | 24.46 → 16.00 | 43.41 → 32.91 | 4 → 4 of 3,291 |
| Sideways | 16.50 → 13.67 | 33.73 → 28.61 | 2 → 1 of 1,038 |
| Forward | 17.05 → 12.59 | 34.92 → 27.17 | 3 → 2 of 1,038 |

**Do not infer a speedup from this table.** The original run also copied
observations and poses for the diagnostic comparisons. The laptop thermally
throttled and cooling pauses between groups of frames differed. Pauses were
outside the service timer. Process CPU includes replay work. Frame service
measures IMU advance through pose publication, excluding phone transport,
JPEG decoding, dashboard and other live nodes. The worst updated room
frame took 222.16 ms. A good p95 does not guarantee every deadline.

A separate cost check replayed the saved supported thumbnail matches
through the reference collector and display DLT, allowing every supported
check regardless of the live stop flag. On the room recording this cost
32.77 ms of thread CPU total for 354 supported checks and 18 candidate
batches, about 0.010 ms per original pose. The largest call took 3.46 ms.
The diagnostic yielded 39 reference points because skipping stationary
checks changes which three views survive. This excludes the existing
thumbnail tracker and the ordinary short-window mapper. No Pi timing is
claimed.

## Reproduction

Use separate checkouts of `cadb6a0` and `14426c0` in a sourced ROS 2 Jazzy
shell. Run each checkout from its root with its own output directory. Keep
the bags and room images local. Set `BAG` to the continuous room bag.

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
out=$(mktemp -d)
rig=config/uno_phone_rig.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$rig" "$out/live.npz"
python3 tools/benchmarking/profile_mapping.py "$BAG" "$out/room.npz" \
  --cv 1 --warmup-ms 250 --trace-map --rig-yaml "$rig" \
  --slam-yaml config/indoor15.yaml --live-mask "$out/live.npz" --match-odom
python3 tools/benchmarking/route_holds.py "$out/room.npz" "$rig" marks.txt --distance-cm 10
```

For a separate diagnostic run, add `--parallax-audit` to the updated
profiler. It reports ray-angle percentiles, median baseline and the count
below the ideal 10 cm bound. The audit changes timing. Disable
`map.reference_tracks` for a short-window-only comparison. For cold-start
board clips omit both mask arguments. Use the
[board depth routine](../../../tools/benchmarking/indoor_report.py) with
the corresponding corner cache. The [room protocol](room-stops.md)
describes stop marking.

**Next test.** Keep 15 FPS. Measure lateral travel in a fresh room scene
with independently measured near and far landmarks. Check each pass for
depth error, coverage, growth during stationary periods and the first
filter rejection stage. Treat these display points as provisional until
that validation passes. Do not use them as independent Kalman observations
or obstacle clearance measurements.
