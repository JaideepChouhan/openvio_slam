# IMU calibration and stationary initialization

## 1. Establish a baseline | 26 December 2026

The Uno subtracts a startup gyro bias, converts the MPU readings to SI units
and sends them over USB. The ROS publisher then multiplies acceleration by
0.9405 on this launch. The numbers below refer to the resulting /imu stream.
A calibration fitted in this domain must never be applied again to an
already corrected stream.

The first 5,975 upright samples span 59.978 s at 99.60 Hz. The largest
interval was 11.1 ms. Motor commands were not used.

| Quantity | X | Y | Z |
|---|---:|---:|---:|
| Mean acceleration (m/s²) | 0.84574 | 0.42901 | 9.90097 |
| Acceleration sample SD (m/s²) | 0.00739 | 0.00730 | 0.01090 |
| Mean angular rate (rad/s) | 0.001444 | 0.001019 | −0.002526 |
| Angular rate sample SD (rad/s) | 0.000804 | 0.000762 | 0.000763 |

The norm of the mean acceleration is 9.94628 m/s². The filter uses
9.81 m/s². The 0.13628 m/s² excess is large compared with short-term
scatter. The transverse components also include physical tilt. One pose
cannot separate tilt, gain and offset. Sample SD is not a continuous-time
noise density. The residual gyro bias is specific to this startup.

### Initialization audit

The old initializer called least squares on undefined H and b and caught
every exception. Its nominal success path also referenced undefined scale.
The three recorded replays below all hit the scale-1 fallback. Pairwise
essential-matrix translation directions have arbitrary lengths. Adding them
cannot establish a common visual scale. The node subsequently overwrote the
orientation from another acceleration buffer and zeroed the pose and velocity.
For exactly inverted acceleration the second alignment used a reflection
with determinant −1, which cannot represent a rigid rotation.
