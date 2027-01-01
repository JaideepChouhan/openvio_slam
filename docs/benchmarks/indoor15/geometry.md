# Indoor15 · Is the depth error in the pixels or the poses?

January 1, 2027 · [Previous triangulation experiment](triangulation.md) · [Benchmark protocol](../README.md) · [Baseline revision](https://github.com/JaideepChouhan/openvio_slam/tree/6a11103)

**On 1,771 scored tracks, median absolute depth error fell from 4.78%
to 2.53%. The 90th percentile fell from 22.33% to 13.18%.** All six
recordings kept their point counts and pose trajectories. One continuous
run still misses the depth target.

![Share of checkerboard tracks above each error threshold, before and after scale revision](geometry.png)

## The diagnostic

Take one admitted point. Keep every feature location, observation time and
camera intrinsic fixed. Run the same direct linear transform (DLT) again,
substituting the camera poses obtained from a stationary checkerboard. If
the result improves, the original set of poses contributed to the error.
If it stays poor, changing the poses alone cannot fix that track.

For each frame we estimate the board pose with PnP using all 48 inner
corners and the measured 23 mm pitch. With camera-to-board rotation R and
the board origin t expressed in camera coordinates, the camera center is
−Rt. For an undistorted, normalized image ray (u, v, 1), its direction
in the board frame is R(u, v, 1). We intersect the first ray with the
board plane to get the reference optical depth. The score covers the
rectangle inside the outermost **inner corners**. It excludes features
elsewhere on the screen, laptop or room.

We require the exact original image timestamp for **every** observed view
in the pose substitution. Interpolation or dropping a view would change
the test. The board supplies a pose reference independent of the estimated
trajectory. Both methods share the same images and camera calibration, so
the comparison cannot measure absolute calibration error or separate all
rotation errors from translation errors.

## Why reprojection looked good

The short-window mapper integrated motion in units of scene depth. It
converted camera separation to metres using the scale available when
a track retired. Later motion could improve that scale estimate, but a point
already in the display map kept the original error.

For example, take a 3 cm sideways camera movement past a feature 60 cm
away. If the estimated movement is 3.6 cm, the same pixel shift implies
a depth of 72 cm. **All projections can still agree despite a 20% depth
error.** With fixed rotations, multiplying both the camera baselines and
the point offset by the same positive factor cancels during projection.

## What changed

We keep the first estimate immediately available. When a later camera–IMU
fit adds evidence, we can revise eligible points in the existing map ring.
For the camera center C that anchored the original short window,

```text
ratio = new scale / last applied scale
revised point = C + ratio × (previous point − C)
```

This scales the entire local camera configuration about C. For an exact
intersection this gives the same result as retriangulating the scaled rays.
With noisy observations we preserve the original pixel residuals. The
orientation and shape of the local path stay fixed. The system stores the nearest
and farthest observed optical depths in scale units. It checks both limits
before each revision, preserving the 0.35–1.50 m range across all views.

- A fresh direct fit must still contain the latest measurement used at
  admission, with at least as many supporting changes as the last accepted
  fit. The observer holds at most 16 changes over 15 seconds.
- A gap, a loss of metric support or a ring overwrite ends eligibility.
  Fixed-thumbnail points and fallback recovery use different scale evidence
  and stay outside this correction.
- We require a normalized camera–IMU fit correlation of at least 0.90
  before revising old points. We selected this empirical threshold during replay.
  The estimator's own acceptance rules stay unchanged.
- No checkerboard data enters the running estimator. No pixels are tracked
  a second time. The display cloud can change after a measurement, so an
  initial depth and its last accepted revision can differ.

See the [revision code](../../../openvio_slam/map/scale_refinement.py)
and [synthetic checks](../../../tests/unit/test_map_scale.py).

## Pose substitution results

All results below are percentages of absolute relative depth error, shown
as **median / 90th percentile**. These are the same tracks in each column.
The first two use the estimated pose window. The last uses PnP camera
poses with the original normalized rays and the same solver. We applied
no new pixel or parallax gate to the substituted poses. Every track in
the comparison produced a finite solution in front of all cameras.

| Recording | Complete tracks | At admission | After revision | With board poses |
|---|---:|---:|---:|---:|
| Dec 28 sideways | 412 | 2.38 / 10.38 | 2.06 / 3.34 | 0.23 / 0.68 |
| Dec 28 forward | 162 | 8.49 / 11.29 | 1.48 / 3.41 | 0.69 / 1.63 |
| Dec 29 sideways | 248 | 4.63 / 20.78 | 4.79 / 8.38 | 0.45 / 1.39 |
| Dec 29 forward | 52 | 12.66 / 20.57 | 8.07 / 11.04 | 1.06 / 2.12 |
| Dec 29 continuous | 483 | 8.50 / 31.91 | 3.10 / 29.54 | 0.27 / 0.73 |
| Dec 30 continuous | 285 | 3.92 / 14.32 | 1.32 / 9.14 | 0.23 / 1.09 |

The substitution removes most of the error. The same feature rays can
support substantially better depth. This locates the main loss upstream
of triangulation on these tracks. The scale-only correction recovers part
of the difference. On the Dec 29 sideways subset its median worsens
slightly even as its upper tail improves considerably.

## All scored points and the failed first attempt

The normal depth report requires a board pose only at the first view.
That makes 1,771 points eligible, compared with 1,642 for the stricter
substitution test. This table uses the larger group. Each entry shows
the median and 90th percentile in percent.

| Recording | Scored | At admission | First rule | Final rule |
|---|---:|---:|---:|---:|
| Dec 28 sideways | 412 | 2.38 / 10.38 | 2.06 / 3.34 | 2.06 / 3.34 |
| Dec 28 forward | 164 | 8.26 / 11.29 | 1.51 / 3.39 | 1.51 / 3.39 |
| Dec 29 sideways | 331 | 6.61 / 21.25 | 4.93 / 8.52 | 4.93 / 8.52 |
| Dec 29 forward | 52 | 12.66 / 20.57 | 8.07 / 11.04 | 8.07 / 11.04 |
| Dec 29 continuous | 501 | 8.90 / 31.89 | 3.29 / 28.34 | 3.29 / 29.45 |
| Dec 30 continuous | 311 | 4.08 / 14.05 | 1.44 / 9.16 | 1.44 / 8.49 |
| **Pooled** | **1,771** | **4.78 / 22.33** | **2.53 / 26.43** | **2.53 / 13.18** |

The first rule checked that the new fit shared evidence with the previous
one and had at least as many measurements. It improved every clip's p90,
yet **pooled p90 got worse**. Percentiles depend on the entire distribution.
In the Dec 29 continuous run, a poor scale estimate spread to earlier
points. Between 150.4 and 170.3 seconds, 213 scored points had a median
depth overestimate of 28.7% at admission. The first rule reduced the
median to 27.4% but raised the lower end of the error distribution.
The extra correlation check brought the median overestimate in this
segment to 23.9%. It did little for points initially created at the wrong
scale without a better subsequent fit.

We tried stricter correlation thresholds on the saved data. A 0.93 cutoff
blocked some useful updates. The final 0.90 rule improved 1,050 individual
depths and worsened 582, with 139 unchanged to numerical precision.
A pooled score gives more weight to clips with more landmarks. None of
these replays is a blind validation of the threshold. Depth accuracy over
all required distance bands and independent passes remains unverified.

## Laptop cost

Across the six board replays, frame service p95 ranged from 21.78 to
24.26 ms, with 2 of 13,852 timed frames above 66.7 ms. Process CPU
averaged 11.99–12.54 ms per output. These are sequential laptop replays
with one OpenCV and one BLAS worker, trace capture and pauses for cooling
between groups of images. The pauses are outside the service timer.
These timings exclude live phone transport, the dashboard
and other nodes. We have no Pi hardware result or controlled speedup
claim.

The two new profiler stages, `retain_depths` and `revise_depths`, took
51.19 ms of thread CPU in total over the 8,304 timed frames instrumented
for both stages (Dec 28 clips, Dec 29 sideways and Dec 30 continuous).
That is about 0.006 ms per frame for those methods. This excludes the
ordinary depth checks, snapshot copy on cloud publication and optional
ray logging. Scale metadata uses 448,000 bytes at 8,000 slots. There is
no extra filter state or stored image history.

## Scope and reproduction

We replayed the four December 28–29 checkerboard clips from cold starts.
The two continuous recordings used the original live pose timestamp masks.
The [previous room route](room-stops.md) served as a control. Its 56 points
came from recovered or fixed-reference geometry, so none qualified. Its
six-stop position error remained 2.21 cm RMS. There is no measured landmark
depth in that room. The room filter still fused zero feature tracks.

The display correction leaves the IMU stream, motion output, Kalman state,
covariance and feature decisions alone. We compared their recorded arrays
on the same timestamps. These results measure the **last available revision**
of each point during replay. Immediate obstacle sensing would see the earlier
estimate and cannot rely on a later correction.

Follow the [benchmark guide](../README.md) with the calibrated rig and
a fixed 8 × 6 inner-corner board. After setting `BAG` and extracting
`corners.npz` into `OUT`, run the following for a cold-start clip.

```bash
python3 tools/benchmarking/profile_mapping.py "$BAG" "$OUT/revised.npz" \
  --cv 1 --warmup-ms 250 --trace-map --slam-yaml config/indoor15.yaml \
  --rig-yaml config/uno_phone_rig.yaml
python3 tools/benchmarking/indoor_report.py "$OUT/revised.npz" \
  --cache "$OUT/corners.npz" --bag "$BAG"
```

For a continuous run follow the [mask instructions](triangulation.md#reproduction).
The trace stores flat arrays of normalized rays and raw image timestamps.
The fourth column of `map_uv_depth_views` gives the number of rays per
track. The initial depth is also stored separately. The report returns
`depth.pose_comparison` only for traces containing the full ray history.
To disable revisions, set `map.refine_scale` to `false` in a copy of
the profile. Use the same recording, calibration, pacing and startup mask
for both versions.
