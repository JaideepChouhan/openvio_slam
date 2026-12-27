# Visual velocity in a scene with several depths

## Protocol before collecting data

Freeze the estimator at [8a2de53](https://github.com/JaideepChouhan/openvio_slam/commit/8a2de539e3e1debf9dc0f63bbd44eaf49e3e14fd).
Use the same 0.7 s observer blocks, startup logic, measured mount, observer-only
accelerometer correction and −45.764903 ms shift as in the
[development replays](VISUAL_VELOCITY.md#reproduction-and-operating-limits).
Keep the camera at 640 × 480, one OpenCV thread and one BLAS thread.
Keep motor power off. Use new motion data and retain all completed trials,
including loss of tracking. Do not adjust parameters in response to the scores.

The model assigns a single effective depth to all matched points. A nearby
textured object and a more distant laptop, keyboard and room surfaces can
violate that assumption. With lateral motion, nearby points should shift
more after removing rotation. Verify different motion magnitudes in the
image before describing a recording as a multi-depth stress test.

Use the fixed 23 mm checkerboard for the metric reference. For each new
board recording compare two replays of the same input.

1. The ordinary full-frame observer is the control.
2. The primary measurement excludes the projected board footprint from
   feature selection and tracking using one fixed image region for the
   entire recording. The mask cannot move with the board. Do not feed
   reference depth, poses or velocities into either estimator. Report
   how much image area is excluded. This is a feature exclusion test,
   not a physically target-free scene.

Score exact endpoints using the same [scorer](tools/velocity_report.py).
Compare coverage, first available block after filter initialization,
motion-only coverage, velocity error, alignment and speed ratio. Include
a paired comparison on common windows if their timestamps overlap.
Speed ratio is RMS estimated speed divided by RMS reference speed in
windows faster than 3 cm/s. Include the window counts. Lack of output
is a coverage failure. It must never be treated as accurate zero velocity.

The six development runs averaged 77.4% coverage, 92.3% motion coverage,
6.66 s to first output and 5.32% absolute deviation of speed ratio from
one. Their pooled moving vector RMS was 1.98 cm/s. The seventh recording
was stationary with no scale output. Time the observer separately from
the host replay and offline reference preparation. The earlier laptop
observer cost was 2.24% of one core. No Pi measurement is implied.

Keep raw camera data, IMU streams and local environment details off GitHub.

## First independent recording

The new lateral recording contains 1,363 camera images and 5,479 IMU
messages in 55 seconds. The full keyboard, the screen and surfaces behind
the laptop were visible. No separate printed object could be reliably
identified from the preview. The board detector found the target in all
1,363 frames. Both sequential replays used 1,353 camera updates with zero
resets. Warmup and the IMU right-endpoint requirement explain the reduction.

### Check the scene before scoring

The [parallax check](tools/check_parallax.py) samples disjoint image pairs
250–350 ms apart, removes the integrated camera rotation and selects pairs
with at least 4 px horizontal board motion dominating vertical motion.
Outside the exclusion region it tracks up to 250 points with a 1 px
forward/backward check, requiring at least ten valid correspondences.
It computes horizontal displacement divided by median horizontal board
displacement, preserving sign. This is an offline diagnostic.

Across 73 qualifying pairs the median absolute board shift was 14.15 px
and the median outside track count was 151. The median of the pairwise
25th, 50th and 75th percentiles of displacement ratio was 1.09, 1.16
and 1.24 respectively. This is consistent with foreground surfaces closer
than the display. Small forward motion, rotation errors and uneven texture
limit the precision. It does not measure the physical distance of the
foreground objects.

### What changes when the target is unavailable?

The [replay harness](tools/natural_replay.py) fits a planar homography
in rectified pixels per frame, extends the inner corners by one square
on each side and takes a single convex hull over the entire clip with
a 16 px margin. It rejects missing board detections. The fixed mask
excluded 29.4% of the image. It restricts ORB and checks both KLT
endpoints, including startup and track retirement. It does not paint an
artificial edge into the images. Pixels inside coarse tracking patches
can still contain part of the target. Some non-board features are also
removed. The mask uses the complete clip and is solely for evaluation.

| New lateral run | Full frame | Board features excluded |
|---|---:|---:|
| Matched windows, moving subset | 56, 22 | 51, 20 |
| Overall coverage | 78.7% | 71.7% |
| Reference motion coverage | 95.4% | 86.3% |
| First output after initialization | 10.14 s | 10.86 s |
| Moving speed ratio | 1.089 | 1.065 |
| Moving direction alignment | 0.955 | 0.901 |
| Vector RMS error | 1.34 cm/s | 1.79 cm/s |
| Moving vector RMS error | 1.86 cm/s | 2.67 cm/s |
| MSCKF moving RMS on those windows | 3.49 cm/s | 4.46 cm/s |
| Median effective depth | 0.544 m | 0.427 m |
| Observer CPU at capture rate | 2.45% of one core | 2.55% of one core |
| Replay process CPU per 54.99 s | 25.29 s | 25.78 s |

**Exact shared windows.** On the same 51 intervals, 20 moving, the
control gave 1.83 cm/s moving RMS, speed ratio 1.093 and alignment
0.958. The exclusion run gave 2.67 cm/s, 1.065 and 0.901. The error
increase persists after controlling for timing. Speed magnitude alone
would have hidden the loss of directional accuracy.

The experimental observer excluded the target without changing its
calibration. Against the six development runs, the new exclusion
run lost 5.7 percentage points of overall coverage, took 4.20 s longer
to start and increased moving RMS by 0.69 cm/s. The modest extra observer
CPU does not account for the direction error. These are replay
measurements, not a test of real-time scheduling on the Pi.

### Check an older recording for selection effects

The earlier forward-return clip gave speed ratios of 0.990 and 0.806
across each version's available motion windows. The exclusion hull
covered 40.7% of that image. Motion coverage fell from 90.4% to 77.3%.
Only eight windows, seven moving, had identical endpoints in the two
versions. On that small intersection the speed ratios were 1.037 and
1.006 and moving RMS was 0.96 and 1.27 cm/s. The unpaired difference
therefore cannot be attributed to removal of the target alone. This
older clip was used during development and is not an independent test.
