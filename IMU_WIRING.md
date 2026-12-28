# Wiring check and repeat IMU benchmark · 28 December 2026

We repeated the [standalone IMU experiment](IMU_ONLY.md) after checking
the four individual jumper leads. The original run lost the stream
during hand movement. Before changing bus speed or firmware we tested
whether securing the existing leads was enough.

## Intervention

The operator disconnected the Uno's only supply at the laptop and verified
that the lights were off. Motor power stayed disabled. The operator
checked both ends of GND, the existing 3.3 V supply, SDA and SCL. All
four felt firm. No obvious loose connector or pin mismatch was found.
The bundle was secured to the chassis with slack at both ends before
reconnecting USB. The [Uno pinout](https://docs.arduino.cc/resources/pinouts/A000066-full-pinout.pdf)
and the [sketch](robot_controller/robot_controller.ino) identify A4 as SDA
and A5 as SCL. This records the supply used on this rig only.

The Uno sketch, 400 kHz bus clock, sensor ranges and calibration settings
were unchanged. The [reader](tools/imu_capture.py) listened at 115200 baud.
No drive commands, camera, ROS pipeline or estimator were involved.
Removing USB power, pressing the plugs into their existing sockets and
securing the bundle happened together. These tests cannot assign causality
to any one wire or distinguish a power cycle from mechanical relief alone.

## Stationary comparison

| Measurement | Original 25–85 s | Secured 5–65 s | Secured 5–305 s |
|---|---:|---:|---:|
| Samples | 5,976 | 5,977 | 29,883 |
| Device Hz | 99.61 | 99.61 | 99.61 |
| Firmware fault events | 0 | 0 | 0 |
| Maximum Uno interval (ms) | 11 | 11 | 11 |
| Maximum laptop interval (ms) | 14.71 | 24.26 | 24.26 |
| Mean force magnitude after local calibration (m/s²) | 9.7512 | 9.7489 | 9.7480 |
| Integrated gyro along estimated up (°) | −0.97 | −0.25 | −3.44 |

The five-minute interval includes the first minute. All device ticks
were 10 or 11 ms apart. The laptop saw eight intervals over 15 ms.
Two adjacent pairs had identical six-axis values but advancing ticks.
Neither observation establishes a lost sensor sample.

Over the first and last 30 s of that five-minute interval, mean gyro
Y changed from −0.0070 to −0.0278°/s and Z from −0.0012 to −0.0157°/s.
The packet has no temperature field. We cannot attribute that change to
warming or to wiring. Each boot recalibrates the gyro and the resting
pose changed slightly. The old wiring also passed at rest, so the test
that matters for the communication fault is motion.

Reproduce the two secured windows with the saved capture. Times refer
to the first complete packet in each file. The original windows are in
the [baseline report](IMU_ONLY.md).

```bash
python3 tools/imu_report.py "$file" --start 5 --end 65 --hold config/indoor15.yaml
python3 tools/imu_report.py "$file" --start 5 --end 305 --hold config/indoor15.yaml
```
