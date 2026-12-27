# Visual velocity and metric scale

## 1. Verify the output frame first

The estimator stores position and velocity in the world frame. Its
rotation R_GI maps IMU vectors to that frame. The ROS Odometry pose
belongs to the header frame (odom), while its twist belongs to the
child frame (base_link). Both publishing paths previously copied the
world velocity directly to the twist. A robot facing world +Y could
therefore move forward while the dashboard read zero forward speed.

Both publishers now send `v_body = R_GI.T @ v_GI`. The launch places
the IMU and base_link at the same origin with the same axes. A displaced
child origin would also need an angular velocity cross lever-arm term.
Pose, internal velocity, camera timing, angular twist fields and filter
covariance are unchanged. Existing consumers that rotated the incorrect
twist themselves must remove that workaround. The dashboard labels the
body X component Forward.

A [ROS message test](tests/test_velocity_frames.py) checks both paths
at +90° yaw. World velocity (0, 2, −0.3) becomes (2, 0, −0.3) m/s.
The package initializer also contained orphaned instance assignments
that raised NameError on import. Removing them allows direct testing
without starting a ROS graph.

## 2. Separate optical motion from metric speed

A normalized image displacement alone cannot distinguish a slow camera
near a wall from a faster camera farther away. This experiment uses the
existing rectified KLT pairs, the measured camera mount, and the IMU clock.
It does not read a board size or a depth map. The checkerboard is used
after replay for scoring. No second detector or extra images are needed.

1. Rotate the new ray back into the old camera frame using integrated
   gyro and the startup bias. Divide by its Z component to get q. For old
   normalized point p and shared starting depth Z, camera translation
   d in units of Z satisfies `p - q = d_xy - q d_z`. Centering eliminates
   the two intercepts. Reject outliers, then refit. Require at least ten
   spread-out inliers and 60% support.
2. Sum the translations in a common inertial frame over a block, divide
   by duration T and call the result u. The IMU velocity averaged over
   this block is `Z u - L`, where `L = (R_end - R_start) p_IC / T`.
   This removes the camera motion caused by rotating the mount.
3. Integrate rotated specific force locally in every block, starting at
   zero velocity. Retain final velocity increment D and displacement
   divided by duration M. For adjacent blocks A and B the camera velocity
   change is `D_A - M_A + M_B + L_B - L_A`, up to gravity times the
   separation of the block midpoints. The unknown starting velocity cancels.
4. Difference two consecutive changes, multiplying the earlier one by
   `(T_B + T_C)/(T_A + T_B)`. This cancels a constant world acceleration
   even with uneven frame spacing. Apply the same operation to changes
   in u to get x, and call the inertial result y. Fit effective depth
   `sum(x·y) / sum(x·x)` over at most 16 informative triples within 15 s.
   Require three triples, normalized change above 0.06/s, positive depth
   between 0.1 and 10 m and cosine agreement of at least 0.8. The cosine
   is a diagnostic, not a probability. Overlapping triples are correlated.

Missing track pairs must interrupt the block. In a retrospective validation
fit at 0.5 s, skipping holes while still integrating the IMU across them
gave cosine agreement 0.26. Discarding incomplete blocks gave 0.96. The
online fit uses only completed blocks. A camera gap above 120 ms clears
scale history and a pipeline reset discards the entire observer.

### First causal trial

The published IMU stream, 0.5 s blocks and an experimental measured mount
gave the following results. Coverage is the fraction of initialized time
with output. RMS is the norm of the velocity error in cm/s over windows
with both board endpoints. Gain is the projection onto reference motion
above 3 cm/s, with 1 ideal. Results describe the emitted subset only.

| Run | Coverage | Matched | MSCKF RMS | Observer RMS | Observer gain |
|---|---:|---:|---:|---:|---:|
| Sideways stops | 69% | 55 | 5.18 | 1.82 | 0.64 |
| Validation | 34% | 39 | 6.73 | 2.08 | 0.69 |
| Repeat | 36% | 47 | 8.25 | 3.24 | 0.39 |
| Guard | 71% | 107 | 5.74 | 1.96 | 0.67 |
| First board run | 24% | 30 | 4.03 | 1.39 | 0.44 |

The stationary recording yielded zero estimates. Across all six replays
the instrumented observer used 7.38 thread CPU seconds per 387 recorded
seconds on the laptop. The filter state and final covariance were
identical with the observer enabled and disabled. The consistent gain
below one motivates testing accelerometer calibration and longer blocks.
