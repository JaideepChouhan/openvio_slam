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
