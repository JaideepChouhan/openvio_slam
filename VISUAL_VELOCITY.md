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
