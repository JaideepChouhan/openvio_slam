# Why metric tracking dropped during a turn

December 30, 2026 · [Live recording](../../benchmarks/indoor15/dec-30.md) · [Metric output design](../08-scale/motion.md) · [Indoor15 targets](../../benchmarks/indoor15/profile.md)

## Trace the failure before tuning the filter

The December 30 recording starts before camera initialization. Replay the
entire history with the 4,709 recorded pose timestamps. Starting a fresh
filter at the turn would discard the very scale estimate under test.

At [9cf7898](https://github.com/JaideepChouhan/openvio_slam/tree/9cf7898)
every one of the 99 intervals ending between 118.605 and 125.220 seconds
after the first published pose had a valid optical flow step. All 99 used
raw filter displacement. The scale observer had four accepted changes with
aggregate coherence near 0.83, and the most recent was less than 2.2 s
old when the output switched. The 15 s expiry, camera queue and depth
ceiling did not cause the switch.

The observer compares two changes computed from three consecutive blocks.
The vector x comes from rotation-compensated flow in units of reference
depth per second. The vector y comes from specific force and the rotating
camera offset in m/s. Unequal midpoint spacing is accounted for. If
the scene model fits, y should be close to s times x for a positive scale s.

| Seconds | ‖x‖ (1/s) | ‖y‖ (m/s) | Direction cosine | Original decision |
|---:|---:|---:|---:|---|
| 116.490 | 0.03077 | 0.04913 | 0.9807 | Fourth accepted change |
| 117.969 | 0.04223 | 0.01650 | −0.3372 | First conflict |
| 118.687 | 0.04772 | 0.02827 | 0.7498 | Second conflict disables scale |
| 119.409–124.541 | | | | Eight blocks with insufficient excitation |
| 125.304 | 0.06584 | 0.02105 | 0.9999 | New support clears the conflict count |

The original gate required ‖x‖ > 0.03 and ‖y‖ > 0.015. Among excited
changes, every cosine at or below 0.75 counted as a contradiction.
That made an almost qualifying, correctly sized change as damaging
as motion in an opposing direction. The subsequent quiet blocks could
neither confirm nor contradict the existing fit. Two conflicts persisted
for 6.6 s even though image tracking continued.

During fallback the output copied the filter's position increments.
The IMU-origin displacement along world Y was −8.49 cm. The board gave
+1.17 cm after accounting for the lens offset. Removing visual position
corrections alone from those increments left −6.72 cm. This rules out a
single visual correction as an explanation for the whole discrepancy.
The physical source of the sensor disagreement remains uncertain.

## Reproduce the audit

Use the [setup guide](../../getting-started/README.md). Set `BAG` to a
local continuous bag containing the live odometry from startup. A clean
checkout of the commit introducing this report runs the original estimator.
The [audit](../../../tools/benchmarking/scale_audit.py) instruments offline
replay only. Use the normal benchmark entry point for timing.

```bash
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
OUT=$(mktemp -d)
RIG=config/uno_phone_rig.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$RIG" "$OUT/live.npz"
python3 tools/benchmarking/scale_audit.py "$BAG" "$OUT/replay.npz" \
  --audit-csv "$OUT/scale.csv" --slam-yaml config/indoor15.yaml \
  --rig-yaml "$RIG" --warmup-ms 250 --trace-map \
  --live-mask "$OUT/live.npz" --match-odom
```

Each CSV row ends at the indicated frame. Time restarts with each new
output observer. Blank cosines mean there is no three-block direction
test on that frame. Compare `step`, `conflicts`, `fit_age_s`, `sample` and
`active` separately. Sum the raw world-axis increments from propagation,
zero-velocity updates and visual corrections. Compare that sum with
`raw` and then with the published `output` increments. The Indoor15
profile disables planar corrections. Other profiles can have additional
sources of state changes. Keep recordings and traces local.
