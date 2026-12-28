# Wiring check and repeat IMU benchmark · 28 December 2026

We repeated the [standalone IMU experiment](IMU_ONLY.md) after checking
four of the five IMU jumper leads. The original run lost the stream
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

## Bus clock experiment

With no spare leads available, keep the secured harness and compare
400 kHz with 100 kHz. Only the argument to `Wire.setClock` changed in
the test sketch. The Uno still requests a sample every 10 ms, with a
3,000 µs Wire timeout, the same motor interlock and the same retry logic.

We read and verified a 32,768-byte local flash backup. A fresh 400 kHz
build matched the installed application byte for byte. Both sketches
passed the native MPU guard and recovery harnesses. Arduino AVR 1.8.7
reported 10,708 bytes of program and 510 bytes of globals for both.
Their program images differed in two bytes. After uploading the test
build we verified all flash, including the unchanged bootloader and
data beyond the application. No EEPROM write was requested.

### Timing cost

The first valid packet carried Uno tick 2971 ms on both 400 kHz boots
and 4465 ms on the 100 kHz boot. That is **1.494 s more startup time**
in this comparison. The boot procedure reads 1,000 gyro samples before
streaming. Slower transfers cost time even when the steady 100 Hz rate
fits. Boot ticks exclude bootloader time, and the measurement does not
directly measure sensor latency. In the [loop](robot_controller/robot_controller.ino)
the normal timestamp is taken before the read. A slower bus can change
the delay to acquisition and packet delivery. Recheck camera–IMU timing
before adopting a permanent bus change. The wire packet format and Pi
processing code are unchanged. There was no Pi measurement here.

### Results and decision

| 100 kHz test | Rest 5–65 s | Motion 1, 171–218 s | Motion 2, 247–294 s |
|---|---:|---:|---:|
| Samples | 5,976 | 4,682 | 4,577 |
| Firmware events | 0 | 0 | 1 |
| Maximum Uno interval (ms) | 11 | 11 | 1,061 |
| Laptop p99 / max (ms) | 10.54 / 18.72 | 10.55 / 18.50 | 10.78 / 1,060.92 |
| Samples above 10°/s | 0 | 2,298 | 1,896 |
| Angular speed p95 / peak (°/s) | 0.12 / 0.22 | 123 / 179 | 115 / 167 |

These window times start at the first packet of the separate 100 kHz
capture. The whole capture contained 29,663 data packets in 298.85 s
and zero checksum failures. The main movement spans were about 29 and
22 s. The rest window and first motion window both ran at 99.61 Hz.
At tick 264139 both the initial transaction and the retry timed out
(5 / 5). Ticks 264129 and 265190 bracket the gap. The last received
speed was 13.74°/s. The stream recovered without intervention.

Both speeds failed on the second motion trial. The smaller number
of events than the original capture cannot establish a reliability
improvement from these short, unmatched trials. The 100 kHz change
also does not establish better accuracy. Comparing the initial and final
three-second holds using `--tilt config/indoor15.yaml` gave a 5.17°
discrepancy on the first 100 kHz movement versus 0.93° on the first
secured 400 kHz movement. The motions differed. We excluded discontinuous
runs from tilt integration.

### A clue to check on the bench

Mean firmware X specific force over the ten readings immediately
before the secured 400 and 100 kHz gaps was −5.54 and −5.74 m/s²
respectively. This prompted a retrospective check. Take the arithmetic
mean of each sliding group of ten X readings wholly within each of the
47 s motion windows. Exclude groups spanning a device interval over
15 ms. Count a group when its mean is at or below −5 m/s².

| Window | Matching / eligible groups |
|---|---:|
| Original | 41 / 3,475 |
| Secured 400 kHz first | 0 / 4,673 |
| Secured 400 kHz second | 9 / 4,575 |
| Secured 100 kHz first | 0 / 4,673 |
| Secured 100 kHz second | 45 / 4,559 |

These groups overlap and the threshold was chosen after observing the
faults. The 100 kHz second run also entered this range without another
failure. None of the original nine completed gaps had a preceding
ten-sample mean this low. Specific force includes gravity and translation.
This provides a clue for checking harness movement and board support,
not a trigger condition or a direction-dependent software fix.

**Keep 400 kHz.** We restored the original application and verified
all 32,768 flash bytes against the saved image. The 100 kHz build was
experimental only. No backup or device-specific binary is published.

After restoration the full rest recording yielded 6,624 valid samples
in 66.49 s with zero firmware events and zero checksum failures. Its
5–65 s window measured 99.61 Hz and an 11 ms maximum device interval
despite one 56.29 ms laptop arrival interval. The reader was closed.

## Follow-up check of the fifth wire

The original inspection covered VCC, GND, SDA and SCL. It missed the
separate AD0 jumper shown in the [corrected diagram](docs/robot-wiring.png).
With all power disconnected, the operator traced AD0 to Uno GND and
confirmed both ends felt firm with slack. Keep both ground leads in
place. GND is the supply return and AD0 selects the address.

The [Uno firmware](robot_controller/robot_controller.ino) uses 0x68.
The [MPU-6500 specification, section 6.2](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6500-datasheet2.pdf#page=30)
describes how AD0 low selects 0x68 and high selects 0x69. A change to
0x69 could leave 0x68 unanswered. The previous captures did not probe
0x69 or measure AD0 voltage. They cannot establish an address change
or identify this jumper as the cause of the timeouts.

For a full harness replacement use five short matching jumpers with
the same routing and slack. Inspect both headers and
solder joints with power removed. If faults persist, measure voltage
at the IMU and observe SDA/SCL during a bench test before replacing the
sensor. Keep motor power disabled. No queue, timing or estimator setting
can supply samples missing from the controller.
