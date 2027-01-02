# Indoor15 · Three measured round trips in a room

December 31, 2026 · [Tested revision](https://github.com/JaideepChouhan/openvio_slam/tree/0f9906d) · [Targets](profile.md) · [Previous live run](dec-30.md) · [Position experiment](../../experiments/08-scale/position.md)

**Keep the 15 FPS profile. The pipeline kept up with the received images, but position and mapping failed this test.**
The robot returned to its starting mark three times. Camera position error at
those returns grew from **7.08 to 27.17 to 44.23 cm** against a 3 cm final
target. There were no missing poses inside the published time span. No sparse
points were admitted.

The [follow-up recovery experiment](recovery.md) replays this recording
with an updated output model. The live baseline below is unchanged.

![Forward position initially tracks the 10 cm move but drifts backward on later trips. The ruler marks show the six independently labelled stops.](room-stops.png)

## What we measured

We stopped the setup run and restarted all seven components before recording
the room test. The estimator initialized on a static indoor view with nearby
furniture and more distant wall detail. There was no checkerboard in the
test view. The calibrated phone streamed 640 × 480 landscape with 15 FPS
selected. The Uno used the replacement leads. Motor power stayed off.

A ruler outside the image defined two marks 10 cm apart along the chassis.
The operator moved the robot by hand and confirmed each stop separately,
with the same chassis point and parallel edge, and confirmed the ruler
remained fixed. The estimator received no distance, stop labels or resets.
This was a **new recording**, scored before any parameter changes.

| Stop | Expected forward (cm) | Estimated forward | Left | Up | 3D error (cm) |
|---|---:|---:|---:|---:|---:|
| B1 | 10 | 12.26 | −0.08 | 1.13 | 2.52 |
| A1 | 0 | 1.78 | 1.95 | 6.57 | 7.08 |
| B2 | 10 | 3.20 | 2.43 | 8.27 | 10.98 |
| A2 | 0 | −24.29 | 8.28 | 8.93 | 27.17 |
| B3 | 10 | −32.90 | 16.36 | 7.07 | 46.46 |
| A3 | 0 | −41.09 | 15.33 | 5.75 | 44.23 |

**Six-stop position RMSE was 28.95 cm.** Mean absolute error in the
length of the six individual legs was 5.62 cm. Leg length alone hides
direction errors. On the third forward move the estimated camera went
backward by 8.61 cm along the route. During the first stationary minute
the peak estimated camera displacement was only 1.30 mm.

The [scorer](../../../tools/benchmarking/route_holds.py) reconstructs
camera centers as `p_GI + R_GI p_IC`. Each stop uses the coordinate medians
of two seconds of poses starting 0.5 s after the manual timestamp, with
A0 as the only origin. The initial mean body X axis projected horizontally
defines forward. There is no fitted scale or per-leg alignment. The RMS
weights each of the six subsequent stops equally.

This is a manual endpoint reference. The expected camera translation
assumes the chassis returns level with unchanged heading. Ruler alignment,
small rotations and hand motion introduce uncertainty. As a check, optical
flow against A0 and a robust similarity fit at one image per stop yielded
scale ratios of 1.101, 1.083 and 1.092 at B, and 1.015, 0.997 and 1.003
at A. These ratios support repeated approach and return. They cannot
supply metric ground truth. Estimated rotation relative to A0 reached
6.59° at B3, but actual rotation was unmeasured. Continuous trajectory
RMS, absolute orientation accuracy and scene depth remain unverified.
The earlier 1.68 cm checkerboard trajectory RMS uses a different reference.

## How the position diverged

1. **Metric tracking ended during the first stop at B.** Matched replay
   showed 219 of 3,291 poses in metric mode, all between 93.33 and
   108.82 s after the first pose. This includes rest. The observer supplied
   21 velocity samples. When an older observation expired, the scale fit
   fell from three rows to two and produced no valid sample. The next
   four legs each had at most one fit row at a time. The last return
   reached two but still supplied no valid velocity. The observer requires
   agreement between changes in optical flow and integrated acceleration
   within a [15 s window](../../../openvio_slam/estimator/visual_velocity.py).
   Waiting for separate confirmations spaced out the moves. That makes
   this a test of scale recovery after pauses.
2. **Tracked features provided no MSCKF correction.** Replay had at least
   15 active tracks on 99.54% of poses, median 80. Of 21,430 retired
   track decisions, none yielded an accepted visual constraint. The
   display mapper considered 2,184 candidates and retained zero points.
   The live log also showed zero fused tracks and zero map points.
   Feature count cannot certify usable geometry. This run does not
   isolate which triangulation or rejection check dominated.
3. **The fallback output lost two large corrections.** At 169.36 and
   194.79 s the internal filter's world X position changed by +32.2 and
   +38.4 cm between poses. These are estimate changes. They do not imply
   physical jumps. In fallback, [MetricMotion](../../../openvio_slam/estimator/metric_motion.py)
   predicts from velocity and moves toward the filter increments at up
   to 5 cm/s. When the remaining correction exceeds 10 cm, it moves its
   reference to enforce the cap. On these frames that shifted the
   reference by −21.98 and −28.15 cm along world X. The output keeps
   that lost displacement even after it has time to settle.

| Same recording | Six-stop RMSE | Final error |
|---|---:|---:|
| Live and exact matched replay | 28.95 cm | 44.23 cm |
| Replay with position anchor off | 28.97 cm | 44.26 cm |
| Offline fallback calculation retaining pending corrections | 9.93 cm | 12.70 cm |

Both complete replays shared all pose timestamps, filter states and
output quaternions. The current replay reproduced live body position and
quaternion arrays exactly. The view-based position anchor made zero
alignment adjustments. Disabling it also changes the lever-arm and target
scale logic, explaining why the two rows can differ slightly.

For the third row, we started at the last metric pose and first verified
that the original fallback rule reproduced every subsequent output
position. We then removed only the pending-distance cap in that calculation,
keeping the rate limit and the same recorded filter states and velocities.
This isolates the effect of discarded corrections. It does not establish
that large corrections are reliable. Retaining them can make the output
move long after the chassis stops. **No runtime settings changed.**

## Throughput and computation

| Stream | Samples | Mean rate | Longest timestamp interval |
|---|---:|---:|---:|
| IMU | 25,163 | 99.61 Hz | 11.1 ms |
| Camera | 3,356 | 14.07 Hz | 205.3 ms |
| Odometry | 3,291 | 14.07 Hz | 205.3 ms |

The camera barely cleared the 14 Hz minimum. The first published image
timestamp was 4.55 s after the first image. There were 64 earlier images
and one after the last pose at recorder shutdown. Every one of the
3,291 in-span images matched a corrected pose timestamp. There were zero
queue drops, zero resets and three late frames kept. The final IMU
diagnostics showed no checksum errors, retries, recoveries or bad events
across 126 snapshots. Two camera interruptions near 0.92 s during setup
preceded the cold restart and are excluded from this table.

Recorder receipt time minus corrected pose header time was 123 ms median,
**199 ms p95** and 437 ms maximum. 46 poses exceeded 250 ms. The p95
target passed, but such tails matter for control.

| Seven laptop components | Mean cores | p95 cores | Peak sampled PSS |
|---|---:|---:|---:|
| Initial still window, 60 s | 1.31 | 1.63 | 383.9 MiB |
| Route including pauses, 162 s | 1.32 | 1.66 | 386.2 MiB |
| Combined including transition, 224 s | 1.32 | 1.65 | 386.2 MiB |

We used two-second process CPU deltas and proportional memory samples
on an AC-powered i7-8650U with a connected dashboard. One core means
one CPU-second per second. Combined means were VIO 0.540 cores, dashboard
server 0.403, IMU 0.208, camera bridge 0.085, rosbridge 0.061, phone relay
0.019 and static transforms 0.002. The recorder averaged another 0.264
cores. Browser rendering, recording, monitoring and phone work are outside
the seven components. The busiest VIO thread peaked at 45% of one core
over a two-second interval. Peak sampled package temperature was 83 °C
with no new throttle counts in this live window. Short spikes can escape
two-second sampling.

The previous live windows used 1.42–1.43 cores at 14.98 Hz with pose age
p95 of 220–222 ms. This run received fewer images and did no successful
visual filter updates. Its lower cost cannot be extrapolated to a populated
map or a [Raspberry Pi](../raspberry-pi/budget.md).

The current offline worker took 21.69 ms p95, 43.43 ms p99 and 54.64 ms
maximum from IMU advance to publication. All 3,291 frames were inside
66.7 ms. The position-anchor-off run took 26.44 ms p95 and missed one
deadline. An accelerated run triggered thermal throttling and was
discarded. We paused between batches of 15 images outside the timers.
The throttle counter was stable during the current timed batches and
increased during the comparison. Use the timings for budget checks
only. The same drift reproduced with zero offline deadline misses.

## Repeat the test

Record from startup with the same [rig](../../../config/uno_phone_rig.yaml)
and [profile](../../../config/indoor15.yaml). Keep the ruler out of view.
For each confirmed stop write its label and the host Unix time in
nanoseconds to a fresh text file, for example `echo "A0 $(date +%s%N)" >> marks.txt`.
Use A0, B1, A1, B2, A2, B3, A3, allowing at least three seconds after
each timestamp before moving. Our labels were 62.499, 108.396, 131.174,
155.276, 175.481, 203.160 and 225.222 seconds after the first pose's
source image. Keep the raw camera data local.

From the repository root in a sourced Jazzy workspace, set `BAG` to the
recording directory and use fresh output paths.

```bash
export ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1
rig=config/uno_phone_rig.yaml
python3 tools/benchmarking/live_trace.py "$BAG" "$rig" live.npz
python3 tools/benchmarking/route_holds.py live.npz "$rig" marks.txt --distance-cm 10
python3 tools/benchmarking/profile_mapping.py "$BAG" replay.npz --cv 1 \
  --warmup-ms 250 --trace-map --slam-yaml config/indoor15.yaml \
  --rig-yaml "$rig" --live-mask live.npz --match-odom
python3 tools/benchmarking/route_holds.py replay.npz "$rig" marks.txt \
  --distance-cm 10 --audit-fallback
```

With newer profiles disable `estimator.align_heading`,
`constraints.confirm_stops` and `estimator.view_recovery` for this historical
benchmark. For the comparison copy the profile, set `estimator.position_anchor`
to `false` and replay to another path. The commands above run without the
local cooling pauses. The audit requires a matched trace ending in fallback
and refuses to score a tail it cannot reproduce.

**Next experiment** — trace the two large filter corrections and test how
to preserve a valid correction without creating motion at rest. Compare
long and short pauses on this recording and a fresh measured route.
Count rejection reasons before increasing the feature budget or easing
geometry checks. Keep the 15 FPS and 100 Hz targets fixed.
