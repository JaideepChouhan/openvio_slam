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

## Motion comparison — the fault remains

The first secured capture closed after its 20-minute timer. It recorded
119,097 valid samples over 1,195.50 s, no firmware events and only 10 or
11 ms device intervals. A brief disturbance was visible, with only six
samples above 10°/s. It was not a full motion test. Both movement repeats
below used a fresh serial session without restarting between them.

![Angular speed and missing data before and after securing the jumpers](docs/imu-wiring.png)

| 47 s receipt window | Original 128–175 | Secured 1, 39–86 | Secured 2, 168–215 |
|---|---:|---:|---:|
| Valid samples | 3,563 | 4,682 | 4,593 |
| Fault events | 10 | 0 | 1 |
| Completed device gaps >15 ms | 9 | 0 | 1 |
| Largest completed interval (ms) | 5,796 | 11 | 903 |
| Laptop p99 / max (ms) | 10.68 / 5,795.63 | 10.66 / 39.58 | 10.57 / 902.97 |
| Samples above 10°/s | 3,050 | 2,935 | 1,984 |
| Angular speed p95 / max (°/s) | 137 / 205 | 86 / 143 | 101 / 153 |
| Still streaming at end | No | Yes | Yes |

The observed main movement spans were about 36 and 25 s respectively.
The windows include rests and the motions were different. The table does
not establish a percentage improvement. The second run failed even with
a lower recorded peak speed than the original. Both runs together, plus
the intervening holds and small movements, produced 21,572 valid samples
over 217.43 s, one fault and zero failed serial checksums.

At tick **182473** the sample transaction timed out (5). The identity
probe then received an address NACK (2). FF bytes are unread fields.
Valid samples bracketed the outage at ticks 182463 and 183366.
The laptop saw 902.97 ms between the same packets. The last received
angular speed was 21.91°/s. The stream recovered automatically. The
timing and firmware record localize this outage to the sensor transaction
path. There is no evidence here that a larger host queue would prevent it.

The proposed three clean motion runs have **not passed**. We stopped
this configuration after the second trial failed. Inspect the harness,
power and bus with one change per repeat before trusting it for driving.

```bash
# Use the second secured capture, separately from the earlier rest file.
python3 tools/imu_report.py "$repeat" --start 39 --end 86
python3 tools/imu_report.py "$repeat" --start 168 --end 215
```
