# From sensor time to odometry

[Guide](../GUIDE.md) · [Wiring](../hardware/README.md) · [Launch source](../../launch/openvio_slam.launch.py)

![System architecture](../assets/diagrams/vio-architecture.png)

| Input or output | Owner and role |
|---|---|
| `/camera/image_raw/compressed` | The phone sends landscape JPEG frames through the [TLS relay](../../tools/phone_relay.py) and rosbridge. |
| `/image` and `/camera_info` | The external `slam_project/slam_bridge_node` decodes BGR8 and supplies matching camera metadata. Phone IMU publishing and extra rotation are disabled. |
| `/imu` and `/imu/mag` | [Serial publisher](../../openvio_slam/imu/imu_publisher_node.py) reads the Uno and maps its sample clock. The estimator uses `/imu`. |
| `/diagnostics` | Serial health, packet rate, checksum and MPU recovery counters |
| `/odom` | [VIO node](../../openvio_slam/ros/vio_node.py) publishes a local pose and velocity at eligible camera times. |
| `/openvio/path` and `/openvio/map_points` | Bounded path and sparse display points |
| `/robot_control` | Manual dashboard commands pass through the serial publisher to the Uno. Keep motor power disconnected for sensor tests. |

The IMU callback queues timestamped measurements. The image worker
advances the filter to the corrected image time, tracks features,
processes retired tracks, augments the camera window and publishes a
pose. The [time-offset investigation](../experiments/02-timing/synchronization.md)
explains why the image and pose timestamps differ. A gap in receipt
time can coexist with regular acquisition timestamps.

In [Indoor15](../benchmarks/indoor15/spatial.md) the pose tracker has
priority. Short map-only tracks can fill unused slots in one shared
optical-flow pass, up to 80 combined tracks. These points are split off
before pose estimation. They enter only the sparse display map.
The [contrast and motion ranking](../benchmarks/indoor15/texture.md)
uses the previous frame to prioritize weak corners during movement.

The default live ports are 8443 for the phone relay, 9090 for rosbridge,
8080 for the dashboard and 8765 for dashboard WebSocket traffic.
The dashboard preview has its own rate limit. Measure throughput with
sensor and pose timestamps.
