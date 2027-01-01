# Indoor15 · Finding more corners on low-contrast objects

January 1, 2027 · [Previous selector](spatial.md) · [Object measurements](objects.md) · [Acceptance targets](profile.md)

**The blue box at 39 cm went from two usable depth samples to 41.**
Those samples spread from two to 13 of the 16 regions on its face.
Across all three recordings the number of scored box samples rose from
101 to 253. The combined peak remained 80 full-resolution tracks.

![Before and after coverage on the three box faces, projected into the same reference view](texture.png)

## Where the corners went

The [previous mapper](spatial.md) first ranked the strongest FAST corners
in each image cell. It then filled the least occupied cells first. On the
blue artwork the detector could see corners, but they competed with the
box outline, keyboard and screen. The high-contrast response often won.

We saved the primary tracks, rectified frames, moving decisions, camera
windows and scale updates during a cold replay. This let us test selection
and forward optical flow without rerunning the estimator for each trial.
In the 39 cm recording the original selector made 69 refill attempts.
After the existing-point exclusion mask, FAST returned 554 responses
inside the measured face across those attempts. Only eight became tracks.
Five lasted at least four views and reached a window with enough baseline.
Two passed triangulation and the map checks. These counts include repeated candidate
observations of the same physical corner.

| 39 cm diagnostic trial | Tracks started inside face | Scored depth samples |
|---|---:|---:|
| Original FAST-25 and grid priority | 8 | 2 |
| Lower FAST threshold to 12 | 5 | 0 |
| Prefer candidates farthest from occupied pixels | 20 | 7 |
| Normalize FAST response by squared local contrast with a 15-level offset | 38 | 16 |
| Rank patch change by local contrast with a 25-level offset | 57 | 28 |
| **Rank patch change by squared local contrast with a 25-level offset** | **83** | **41** |

The distance trial picked the farthest remaining point after each choice.
The final two trials retained grid ceilings but removed the empty-cell
priority. The selected trial kept 78 tracks through the four-view and
baseline checks. We also tried other scoring windows, contrast offsets,
softer cell penalties and a lower detector threshold. The table shows
representative trials. These same object recordings guided development,
so the results are in-sample. We checked the selected policy again in the
full estimator with the shared flow pass.

## The ranking rule

For a FAST corner, compare the current and preceding rectified grayscale
images at the same pixel coordinates. Within a 15 × 15 patch, sum the
absolute intensity changes to obtain D. Within the current 21 × 21 KLT
window, measure the intensity range C (maximum minus minimum). Rank by

```text
score = D / (C + max(1, FAST threshold))²
```

A high-contrast edge can produce large changes even when it moves only
slightly. One factor of the denominator normalizes for contrast. The
second gives weaker patches extra weight. The offset limits the gain near
zero contrast. The exponent is empirical. No box location, color, board
measurement or expected depth enters the [selector](../../../openvio_slam/map/spatial_tracks.py).

This score only orders detected corners. Illumination changes, moving
objects, occlusion and rotation can also raise D. A blank surface still
has no corners. Candidates must survive the existing tracking and
multiview checks. This change supplies no additional pose constraints.

- The pose tracker keeps first claim on the 80 slots. Up to 24 spare
  slots may go to map-only tracks. One KLT pass handles both sets.
- Keep the 4 × 5 image grid, six-per-cell admission ceiling, 10 px
  exclusion radius, 12 px border, FAST threshold 25 and 12-view window.
  Motion ranking can serve a partially occupied cell before an empty one.
- Require a metric fit, visual flow above 0.3 px, no applied stop update,
  at least three free slots and four frames since the last search.
  Skip the optional search under queue pressure.
- The [node](../../../openvio_slam/ros/vio_node.py) reuses the previous image.
  Missing or mismatched images and zero change at all candidate locations
  fall back to the original grid policy. No extra camera history is kept.
  OpenCV computes the patch sums and ranges. A 15 × 15 sum peaks at
  57,375 and fits in an unsigned 16-bit array. No second flow pyramid
  or new descriptor set is needed.

## Depth and coverage

The [object scorer](../../../tools/benchmarking/object_depth.py) intersects
each first-view ray with the measured plane using the stationary board's
poses. It projects that intersection onto the original face and divides
the quadrilateral into a fixed 4 × 4 grid. This is independent of the
estimated depth. A region counts once even if the same corner returns in
many frames. Coordinates near cell boundaries can change bins with pose
noise. A cell count describes spread. It cannot identify unique landmarks.

| Starting face | Scored samples | Occupied face cells / 16 | Median absolute error | p90 absolute error |
|---|---:|---:|---:|---:|
| Blue 39 cm | 2 → 41 | 2 → 13 | 5.12 → 5.06% | 6.06 → 9.66% |
| Print 51 cm | 35 → 72 | 8 → 15 | 9.18 → 8.65% | 13.25 → 13.73% |
| Print 36 cm | 64 → 140 | 13 → 15 | 6.76 → 7.85% | 18.44 → 18.98% |

These are revised depths under the original six-pixel inset. The
baseline blue sample is too small to compare error distributions.
Both printed faces gained coverage, with slightly worse p90 errors.
At 36 cm the median also increased. All three pooled results fall
within the 10% median and 20% p90 targets. **No distance is certified.**
Each row pools three moves in one recording. We still need three separate
passes per distance and an independent test with different textures.

As a check against edge leakage, we increased the inset to ten pixels
after scoring. The respective counts changed from 0 to 30, 21 to 58 and
50 to 123. Median / p90 errors with the new selector were 5.36 / 9.14%,
8.65 / 13.79% and 8.38 / 19.20%. All admitted points had matching
board timestamps in these cold replays.

## What changed elsewhere

| Recording | Total map admissions | Occupied image cells / 20 | Position RMS / end (cm) | Attitude RMS |
|---|---:|---:|---:|---:|
| Blue 39 cm | 874 → 954 | 15 → 15 | 4.41 / 7.95 | 3.14° |
| Print 51 cm | 932 → 975 | 13 → 13 | 3.15 / 6.62 | 2.13° |
| Print 36 cm | 878 → 954 | 13 → 12 | 2.57 / 2.24 | 1.27° |

The new policy trades some previous supplemental points for others. It
lost one occupied full-image cell at 36 cm. All 2,165 admissions from
the earlier primary and reference-only control survived, matched by
first timestamp, pixel, revised depth and view count with multiplicity.
Screen p90 stayed at 2.06%, 6.68% and 6.51% respectively. Position and
attitude still miss the project targets in the first two recordings.

On the [room route](room-stops.md), both policies yielded 56 admissions,
14 occupied image cells, 2.21 cm stop RMS and 1.06 cm final error.
The room has no independent depth reference. It provided little opportunity
to add points, with only 0.10 supplemental tracks per frame on average.

We compared [4803e52](https://github.com/JaideepChouhan/openvio_slam/tree/4803e52)
with [52d48c3](https://github.com/JaideepChouhan/openvio_slam/tree/52d48c3)
using identical recording inputs, warmup and tracking settings. The room
replays used the same live pose mask and `--match-odom`. All four pairs
had **identical saved non-map arrays**, including the output trajectory,
raw filter states, final covariance, update decisions, primary track
counts and visual velocities. There were no synchronization rejects or
resets. These checks establish replay consistency for the same inputs.
The additional mapping work could still affect which images a busy
live system processes.

## Cost at the 80-track limit

The i7-8650U laptop stayed on battery, sampled once per second. We
limited OpenCV and OpenBLAS to one thread each, ran all four controls
sequentially, then ran the revised policy in the same order. The
first sweep consumed recorded 15 FPS images as fast as the estimator
could process them. It used the original sensor timestamps.

| Replay | CPU ms/sample before → after | Service p95 ms before → after | Over 66.7 ms before → after | Timed outputs |
|---|---:|---:|---:|---:|
| Blue 39 cm | 18.18 → 18.19 | 30.55 → 31.40 | 0 → 0 | 1,164 |
| Print 51 cm | 17.21 → 17.13 | 28.37 → 27.11 | 1 → 0 | 939 |
| Print 36 cm | 17.16 → 16.32 | 27.88 → 25.18 | 1 → 0 | 1,072 |
| Room | 16.38 → 16.58 | 26.15 → 27.16 | 2 → 1 | 3,291 |

Process CPU across all four runs averaged 16.95 → 16.91 ms per saved
sample, including one initialization sample per object recording.
Treat that small difference as run-to-run variation. Service time covers
IMU advance through publication. It excludes camera transport, JPEG
decoding, queue delays, the recorder and dashboard. The 80-track
ceiling held across every run. The peak supplemental count was 24.

### Isolating the cost of ranking

We replayed the original refill decisions with identical grayscale
pairs, occupied pixels and slot counts. For each refill we timed both
policies four times, alternating order, and took each policy's median
thread CPU. The last column sums paired differences and divides by
all timed outputs, including frames with no refill.

| Clip | Original refills | Median CPU per refill, grid → revised | Added CPU per output |
|---|---:|---:|---:|
| 39 cm | 69 | 2.06 → 2.71 ms | 0.039 ms |
| 51 cm | 50 | 2.28 → 2.88 ms | 0.034 ms |
| 36 cm | 53 | 2.32 → 2.98 ms | 0.033 ms |

This isolates ranking on the original schedule. Track survival can
change the next refill time and the number of triangulations in a full
run. The selector uses temporary image buffers for change and local
range. It reuses the existing previous frame. Measure memory on the Pi
before drawing conclusions about the complete stack.

### Replay at camera cadence

We repeated the 39 cm clip with `--pace-15fps`, first the revised
selector and then the original grid on the same build. The laptop was
on battery at the start and end of each replay. One earlier attempt was
terminated before it produced a trace and is excluded. Each completed
run had 1,164 timed outputs and exactly reproduced its own unpaced
estimator and map arrays.

| Policy | CPU ms/sample | Service p95 ms | Worst ms | Over 66.7 ms | Replay wall time |
|---|---:|---:|---:|---:|---:|
| Original grid | 46.18 | 86.15 | 194.63 | 174 | 84.53 s |
| Contrast and change | 41.46 | 74.01 | 144.08 | 92 | 82.44 s |

**The revised policy missed the 50 ms p95 target.** The slowest
revised frame took 144.08 ms elapsed. ORB replenishment used 50.21 ms
of thread CPU, IMU advance 41.41 ms and the spatial update 0.04 ms.
This is one frame. Clock scaling, scheduling and background work can
change timings between runs. The paired refill check above gives a
more direct measurement of ranking cost.

Pacing introduces waits before the service timer. Late frames rebase
the deadline, so every eligible input is still processed. Counts above
66.7 ms indicate late service. Actual drops require a live measurement. Neither
throughput nor paced replay establishes a live 15 FPS guarantee on
the laptop or Raspberry Pi.

## Repeat locally

Follow the [replay setup](../README.md). Keep recordings local and the
live pipeline off for the timing check. Set `BAG` to a 15 FPS bag
directory and `OUT` to a fresh directory with its corresponding
[corner cache and measured face outline](objects.md). The first run
below uses the new default and the second restores the grid control.
Omit `--pace-15fps` for the throughput sweep. Use fresh output paths
for each comparison.

```bash
export ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1
cp config/indoor15.yaml "$OUT/new.yaml"
sed 's/spatial_ranking: contrast_motion/spatial_ranking: grid/' \
  config/indoor15.yaml > "$OUT/grid.yaml"
for mode in new grid; do
  python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT/$mode.npz" \
    --cv 1 --warmup-ms 250 --trace-map --pace-15fps \
    --slam-yaml "$OUT/$mode.yaml" --rig-yaml config/uno_phone_rig.yaml
  for inset in 6 10; do
    python3 tools/benchmarking/object_depth.py "$OUT/$mode.npz" \
      "$OUT/corners.npz" "$OUT/face.json" --bag "$BAG" --inset-px "$inset"
  done
done
python3 - "$OUT" <<'PY'
from pathlib import Path
import sys
import numpy as np
out = Path(sys.argv[1])
with np.load(out / 'grid.npz') as old, np.load(out / 'new.npz') as new:
    assert set(old.files) == set(new.files)
    for key in old.files:
        if not key.startswith('map_'):
            np.testing.assert_array_equal(old[key], new[key], err_msg=key)
PY
```

Read `points.combined_active_peak` from the profiler's second JSON
object. Check `occupied_cells`, the `face_grid` counts and
`revised.absolute_pct_p50_p90` in each object score. To restore the old
policy, set `map.spatial_ranking` to `grid`. Profiles that omit this option
retain the old policy.

**Next test.** Keep 15 FPS and the existing cap. Use a previously unseen
low-contrast object, then a high-contrast face at the same depth. Record
three independent passes per surface with fixed lighting. Check the depth
tail, timestamp age and queue losses before increasing the workload.
The [Pi acceptance test](../raspberry-pi/budget.md) remains outstanding.
