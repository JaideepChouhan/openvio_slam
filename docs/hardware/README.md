# Tested robot and phone

[Guide](../GUIDE.md) · [Live setup](../getting-started/README.md) · [Wiring experiments](../experiments/06-reliability/wiring.md)

![Robot wiring with the five IMU connections](../assets/diagrams/robot-wiring.png)

The test rig uses a landscape phone, an Uno and an MPU IMU.
This table records the inspected build. Verify the pin labels and
electrical requirements for a different breakout before connecting it.

| IMU | Uno | Purpose |
|---|---|---|
| VCC | 3.3 V | Sensor supply on the tested module |
| GND | GND | Return |
| SDA | A4 / SDA | I²C data |
| SCL | A5 / SCL | I²C clock at 400 kHz |
| AD0 | GND, separate jumper | Select address 0x68 |

The tested driver channel assignment is M1 left and M2 right.
The [controller sketch](../../firmware/robot_controller/robot_controller.ino)
uses D5/D4 for left PWM/direction and D6/D7 for right PWM/direction.
The USB link runs at 115200 baud. The 43-byte sample frame begins
with AA 55 and carries a millisecond tick, nine floats and an XOR
checksum. See the [protocol history](protocol.md) and
[current parser](../../openvio_slam/imu/imu_publisher_node.py).

Disconnect all power before inspecting wiring. For hand-held tests
leave motor power off, support the chassis and allow cable slack.
The phone and IMU must stay rigidly attached. Recheck calibration
after changing the mount, camera or resolution.
