# Indoor15 · Sharing 80 tracks between odometry and the map

January 1, 2027 · [Targets](profile.md) · [Measured objects](objects.md) · [Replay guide](../README.md)

**Keep the pose tracker first in line.** On the same three recordings,
the mapper found **101 points on the box faces**, up from 11 in cold
replay. Total map admissions rose **24%**, from 2,165 to 2,684.
The two recordings with dark print account for 99 of the 101 box points.
The blue artwork still has too few points to judge depth accuracy.
The reliable depth range remains unverified.

**Follow-up.** The [low-contrast experiment](texture.md) revises the
ranking of supplemental tracks. To reproduce the original selection
reported below, set `map.spatial_ranking` to `grid` for both modes.

![Distribution of map points before and after sharing spare tracks, by image cell](spatial.png)

## Why the box was missing

The [ORB extractor](../../../openvio_slam/frontend/orb_extractor.py)
asks OpenCV to rank features across the image. Its 4 × 5 grid then
limits each cell to six. If strong patterns on the screen take the
available places, deleting surplus corners cannot bring back candidates
that never reached the grid.

On the three rectified reference images, a fresh ORB pass retained
24 points each and zero inside the measured faces. Single-scale FAST
at threshold 25 found 16, 90 and 163 raw candidates inside the same
six-pixel inset. Nearby responses can describe the same physical corner.
These counts diagnose selection pressure, not track quality.

## What we tried

All trials used the original 640 × 480 images and IMU data, calibration,
timing and 80 active slots. Values in each column follow the order
**39 cm blue / 51 cm print / 36 cm print**.

| Selection policy | Box points | Camera position RMS (cm) | Screen depth p90 error (%) |
|---|---|---|---|
| Existing ORB | 0 / 0 / 11 | 4.41 / 3.15 / 2.57 | 2.06 / 6.68 / 6.51 |
| Local FAST replaces detection | 0 / 22 / 0 | 5.25 / 8.65 / 4.53 | 49.86 / 24.81 / 50.21 |
| Up to eight additions to ORB | 1 / 23 / 8 | 4.29 / 5.76 / 2.56 | 7.95 / 12.06 / 12.97 |
| **Spare slots for mapping** | **2 / 35 / 64** | **4.41 / 3.15 / 2.57** | **2.06 / 6.68 / 6.51** |

The first prototype sorted FAST-25 responses within each cell, enforced
eight-pixel separation, took up to six per cell in rounds, then computed
ORB descriptors. The second kept ORB and added one FAST point per empty
cell in the refill batch, up to eight. Both changed the correspondences
used by the velocity observer and filter. On the 51 cm clip, the number
of output samples with an active metric fit fell from 444 to 281 and
433 respectively. Even the smaller intervention increased final position
error from 6.62 to 11.53 cm. Changing which features estimate motion made
it hard to isolate the benefit to the map. Both prototypes were rejected.

## How the selected implementation works

1. Keep normal ORB replenishment and MSCKF retirement. Give remaining
   slots to [short mapping tracks](../../../openvio_slam/map/spatial_tracks.py).
   At most 24 of the 80 can be map-only. A primary refill reclaims them
   immediately. No primary tracks means no supplemental tracks.
2. During an active metric fit, require mean flow above 0.3 px, no applied
   zero-velocity update and at least three vacant slots. Search at most
   once every four processed frames. Skip optional detection and discard
   pending map batches on queue pressure.
3. Run single-scale FAST using the configured threshold. Exclude a
   12 px border and a 10 px radius around occupied or chosen pixels.
   Rank by the number of points already in the cell, then corner strength.
   This uses no target coordinates, training data or extra descriptors.
4. Use [one forward KLT call](../../../openvio_slam/frontend/klt_tracker.py)
   for the two sets. Split them **before** epipolar RANSAC, velocity,
   stillness and filter updates. Store only coordinates and observations
   for up to 12 views. Clear both sets after a camera or sensor gap.
5. Send retired mapping tracks through the existing baseline, four-view,
   2° parallax, DLT, 0.35–1.50 m depth and 3 px reprojection checks.
   The display map retains its 8,000-point ring and scale revisions.

The cap counts retained full-resolution tracks and inputs to the shared
flow pass. Raw detector responses, the existing thumbnail reference matches
and stored map points are different quantities. Mapping tracks skip pose
RANSAC and rely on multiview checks. A plausible reconstruction can still
be wrong, especially on moving objects or repeated textures.

## Measured geometry

| Starting face | All admissions before → after | Occupied cells out of 20 | Box median / p90 absolute depth error after | Screen samples retained | Position RMS / end (cm) | Orientation RMS |
|---|---:|---:|---:|---:|---:|---:|
| Blue 39 cm | 680 → 874 | 6 → 15 | 5.12 / 6.06% (only 2) | 195 | 4.41 / 7.95 | 3.14° |
| Print 51 cm | 762 → 932 | 8 → 13 | 9.18 / 13.25% | 236 | 3.15 / 6.62 | 2.13° |
| Print 36 cm | 723 → 878 | 11 → 13 | 6.76 / 18.44% | 221 | 2.57 / 2.24 | 1.27° |

Occupancy counts distinct cells containing a first-view pixel of an
admitted point across an entire recording. A repeated observation of
the same physical corner can generate another admission. The original
11 samples at 36 cm measured 7.58 / 17.82%. Coverage improved and the
90th percentile grew slightly. The pose targets still fail on the first
two recordings.

We used the [original face outlines and board protocol](objects.md)
unchanged. The tape supplies the initial plane depth, assuming a flat face
parallel to the image. Board poses transport it to each first view. The
scores use revised depths and exact timestamps with a six-pixel inset.
Each row pools three hand movements in one recording. Neither printed
result proves the requirement of 30 points **per independent pass**.
The different faces also confound distance and texture. The live baseline
had seven box points across these runs. Cold starts have different
filter histories, so the comparison above uses matched cold replays.

### Did changing the map change the pose?

We replayed the [three object recordings](objects.md) and the
[measured room route](room-stops.md) against
[620ad1f](https://github.com/JaideepChouhan/openvio_slam/tree/620ad1f)
using the [new selector](https://github.com/JaideepChouhan/openvio_slam/commit/a655307).
On the room route we matched the recorded odometry timestamps with
`--live-mask` and `--match-odom`. There was no marker mask on the object
runs. The old code also reproduced the earlier cold object controls.

Across all four comparisons, **every saved non-map array was identical**,
including timestamps, output and filter states, feature decisions, velocity
samples, primary track counts, metric support and final covariance.
Matching first-view timestamp, pixel, revised depth and view count with
multiplicity retained all 2,221 original admissions and added 519.
The map-only points did not create extra accepted MSCKF updates.

The room still produced 56 points in 14 cells. Only 11 additional candidates
reached triangulation and none survived. Stop RMS remained 2.21 cm, with
1.06 cm final error on the three 10 cm round trips. This route checks
odometry. It has no independent depth labels.

## Computation

The first sweep on the AC-powered i7-8650U laptop used one OpenCV thread
and one OpenBLAS thread. We ran the controls sequentially, followed by
the changed version. The first sweep ran faster than real time with
temperature-dependent pauses every 15 input frames, outside service
timers. These are measurements of estimator replay. They exclude the
phone, JPEG transport, other ROS nodes, live queues and the dashboard.

| Recording | Process CPU ms/sample before → after | Service p95 ms before → after | Frames >66.7 ms before → after | Published frames per run | Mean supplemental tracks |
|---|---:|---:|---:|---:|---:|
| 39 cm | 13.66 → 13.79 | 26.10 → 25.68 | 0 → 1 | 1,164 | 5.83 |
| 51 cm | 12.98 → 13.22 | 24.74 → 25.54 | 0 → 0 | 939 | 5.18 |
| 36 cm | 13.65 → 15.83 | 26.52 → 35.42 | 0 → 7 | 1,072 | 4.90 |
| Room | 13.12 → 18.40 | 24.35 → 49.47 | 5 → 54 | 3,291 | 0.10 |

Process CPU divides replay CPU seconds by saved output samples. Each cold
object run also saves one initialization sample. Service time runs from
IMU advance through odometry publication. All four combined peaks were 80.
The new selection and retirement step averaged 0.107, 0.127, 0.161 and
0.018 ms of thread CPU per saved sample, respectively. Additional KLT
and triangulation costs are accounted for in their own stages.

**The slow tail matters.** The 36 cm replay sampled a peak package
temperature of 95 °C. The room p95 was just inside the 50 ms target and
54 frames exceeded a camera period. The room's mean IMU advance CPU
rose from 4.50 to 6.80 ms and rectification rose from 1.86 to 2.42 ms,
both outside the selector. Its slowest frame took 153 ms elapsed and
48 ms of thread CPU. These sequential runs cannot isolate the cost of
the new code from changing host load and clock speed.

### Paced 36 cm repeat and power state

We added `--pace-15fps` to [the profiler](../../../tools/benchmarking/profile_mapping.py).
It spaces input images before timing the update, preserves sensor timestamps
and IMU order, and rebases after overruns. It never simulates a live queue
dropping frames. Each run produced 1,072 timed publications. Pauses can
change processor frequency, so a cooler run can still take longer.

During the first pair the laptop switched to battery. The selector-on
run measured 43.31 ms p95 with two overruns. The subsequent off run
measured 76.55 ms with 96 overruns. We excluded that pair from the cost
comparison because the power conditions changed.

For a fresh pair we logged AC status every second. Both runs stayed
on battery. We ran the original policy first, then enabled the selector
on the same build and recording.

| Policy | Process CPU ms/sample | Service p95 ms | Worst ms | Over 66.7 ms | Replay wall time |
|---|---:|---:|---:|---:|---:|
| Off | 45.68 | 80.58 | 164.00 | 131 | 76.98 s |
| On | 39.86 | 67.18 | 202.42 | 58 | 76.16 s |

The selector update averaged 0.346 ms of thread CPU per sample.
Both runs missed the 50 ms p95 target. Host power policy,
clock speed and other work affect both runs. A single pair cannot give a
portable CPU overhead estimate. The geometric results matched the initial
36 cm comparison exactly. Keep the frame rate and track cap fixed until
the live stack has timing headroom on the target hardware.

## Reproduce the comparison

Use the [recording prerequisites](../README.md) and a 15 FPS bag.
Set `BAG` to its path and `OUT` to a fresh directory containing the
matching [corner cache and face outline](objects.md). Use one output
directory per recording. The phone images and recordings stay local.

```bash
export ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1
sed 's/spatial_tracks: true/spatial_tracks: false/' config/indoor15.yaml > "$OUT/off.yaml"
cp config/indoor15.yaml "$OUT/on.yaml"
for mode in on off; do
  python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT/$mode.npz" \
    --cv 1 --warmup-ms 250 --trace-map --pace-15fps \
    --slam-yaml "$OUT/$mode.yaml" --rig-yaml config/uno_phone_rig.yaml
  python3 tools/benchmarking/object_depth.py "$OUT/$mode.npz" \
    "$OUT/corners.npz" "$OUT/face.json" --bag "$BAG"
done
```

The profiler's second JSON object reports `points.combined_active_peak`,
`spatial_peak` and `spatial_mean`. The legacy `active_peak` and saved
`active_tracks` count primary tracks only. In a live depth trace, add
`active_tracks` and `spatial_tracks` element by element. Adding separate
peak values would overstate the number tracked at the same time.

Check exact estimator equality and count preserved map observations
without relying on map insertion order.

```bash
python3 - "$OUT" <<'PY'
from collections import Counter
from pathlib import Path
import sys
import numpy as np

def points(z):
    return Counter(zip(z["map_image_ns"], map(tuple, z["map_uv_depth_views"])))

path = Path(sys.argv[1])
with np.load(path / "off.npz") as a, np.load(path / "on.npz") as b:
    for field in a.files:
        if not field.startswith("map_"):
            np.testing.assert_array_equal(a[field], b[field], err_msg=field)
    old, new = points(a), points(b)
    print("lost", sum((old-new).values()), "added", sum((new-old).values()))
PY
```

**Next check.** Hold the 15 FPS profile fixed and repeat the blue and
printed faces at the same distance with a cold start per pass. Measure
live frame age, drops and room latency before raising the workload.
The [Raspberry Pi test](../raspberry-pi/budget.md) remains open.
