# Wiring check and repeat IMU benchmark · 28 December 2026

We repeated the [standalone IMU experiment](imu-only.md) after checking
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
and the [sketch](../../../firmware/robot_controller/robot_controller.ino) identify A4 as SDA
and A5 as SCL. This records the supply used on this rig only.

The Uno sketch, 400 kHz bus clock, sensor ranges and calibration settings
were unchanged. The [reader](../../../tools/recording/imu_capture.py) listened at 115200 baud.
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
the [baseline report](imu-only.md).

```bash
python3 tools/diagnostics/imu_report.py "$file" --start 5 --end 65 --hold config/indoor15.yaml
python3 tools/diagnostics/imu_report.py "$file" --start 5 --end 305 --hold config/indoor15.yaml
```

## Motion comparison — the fault remains

The first secured capture closed after its 20-minute timer. It recorded
119,097 valid samples over 1,195.50 s, no firmware events and only 10 or
11 ms device intervals. A brief disturbance was visible, with only six
samples above 10°/s. It was not a full motion test. Both movement repeats
below used a fresh serial session without restarting between them.

![Angular speed and missing data before and after securing the jumpers](../../assets/plots/imu-wiring.png)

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
python3 tools/diagnostics/imu_report.py "$repeat" --start 39 --end 86
python3 tools/diagnostics/imu_report.py "$repeat" --start 168 --end 215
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
directly measure sensor latency. In the [loop](../../../firmware/robot_controller/robot_controller.ino)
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
separate AD0 jumper shown in the [corrected diagram](../../assets/diagrams/robot-wiring.png).
With all power disconnected, the operator traced AD0 to Uno GND and
confirmed both ends felt firm with slack. Keep both ground leads in
place. GND is the supply return and AD0 selects the address.

The [Uno firmware](../../../firmware/robot_controller/robot_controller.ino) uses 0x68.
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

## Did the address move to 0x69?

**No switch was observed.** With all five leads in place, motor power
disconnected and the 400 kHz clock restored, we recorded **16,136 pairs
of identity probes** over 162.34 s. No read at 0x69 succeeded. The Uno
returned its usual WHO_AM_I value of 0x70 at address 0x68 after the gap.
The identity byte is different from the I²C address.

| Receipt window (s) | IMU samples | Probe pairs | Successful reads at 0x69 | Largest Uno interval | Peak rotation |
|---|---:|---:|---:|---:|---:|
| Rest, 0–30 | 2,989 | 2,989 | 0 | 11 ms | 1.7°/s |
| Hand motion, 52–82 | 2,912 | 2,953 | 0 | 780 ms | 209.6°/s |
| Repeat, 121–151 | 2,988 | 2,988 | 0 | 11 ms | 271.2°/s |

Windows include settling. The principal movements lasted about 22 and
19 seconds. The whole capture, including time between windows, contained
16,095 valid samples, one fault, no checksum failures and no missing
probe sequence numbers. Recording stopped partway through a data packet.

### During the interruption

The original read timed out at tick 67734. The first paired probe
started 3 ms later. The ordinary retry got an address NACK. The
following table covers the immediate probe and 40 recovery probes.

| 0x69 result | 0x68 result | Pairs |
|---|---|---:|
| Timeout | Timeout | 29 |
| Timeout | Address NACK | 1 |
| Address NACK | Address NACK | 3 |
| Address NACK | Read 0x70 | 7 |
| Address NACK | Read 0x00 | 1 |

In 28 of the 29 dual timeouts the Uno sampled **both SDA and SCL low**
before and after the transactions. All 16,095 normal pairs had both
lines high at both checks. The laptop measured 780.07 ms between the
same two data packets. A simple alternate address alone would not
explain these observations. The 0x00 read was inconsistent with the
startup identity. The first valid 0x70 reply during recovery came after
28 ms, followed by further failures.

These probes sampled digital pin levels on the Uno. They do not directly
measure AD0, the supply voltage or the waveforms throughout a transaction.
Sequential reads can miss a brief switch, especially while the bus is
unavailable. Keep 0x68 as the operating address. The next discriminating
test is to observe supply voltage at the IMU and SDA/SCL during the same
failure, or substitute a known-good five-wire harness first. Do not infer
a particular bad wire from these digital readings.

### Reproducing the bench diagnostic

The optional `OPENVIO_AD0_TEST` build disables motor commands and clamps
PWM to zero. Use it only with the motor supply disconnected and the
standalone serial reader. It emits a 19-byte AA 57 record in addition
to AA 55 samples and AA 56 fault events. No configuration is written
to 0x69. Each probe reads register 0x75 at 0x69 first, then 0x68. Normal
paired reads took a median 256 µs. During recovery the test replaces
each 100 ms wait with ten probe pairs and ten 10 ms delays. Probe traffic
and timeouts change recovery timing, so this run cannot measure a
production improvement in gap duration.

AA 57 payload is little-endian `<I8B2H`, then XOR of the payload.
Fields in order are tick (ms), phase (0 sample, 1 failure, 2 recovery,
3 failed startup), expected ID, status and ID for 0x69, status and ID
for 0x68, line masks before and after (bit 0 SDA, bit 1 SCL), elapsed
probe µs and wrapping sequence. Only status 0 indicates a completed read.
Use the first valid IMU receipt as the time origin for window selection.

```bash
arduino-cli compile --fqbn arduino:avr:uno \
  --build-property compiler.cpp.extra_flags=-DOPENVIO_AD0_TEST firmware/robot_controller
g++ -std=c++11 -Wall -Wextra -Werror -Itests/integration/fake_avr -DOPENVIO_AD0_TEST \
  tests/integration/uno_recovery.cpp -o /tmp/uno-ad0 && /tmp/uno-ad0
python3 tools/diagnostics/imu_report.py "$file" --start 52 --end 82
```

The normal build omits all probing. Its 10,708 application bytes matched
the installed program exactly. We read and verified the original flash
before testing, then restored and verified all 32,768 bytes against that
backup. Neither EEPROM nor the bootloader was rewritten.

The post-restore rest check produced 6,326 normal samples over 63.50 s,
no firmware faults or failed checksums and an 11 ms maximum device
interval. Verification included 230 offline Python tests, the phone
scheduler and native guard, recovery and address tests. The serial
protocol script was excluded from offline tests.

## All five leads replaced · 29 December 2026

The operator replaced VCC, GND, SDA, SCL and AD0. We kept the
restored 400 kHz Uno firmware, 100 Hz sample target and 115200 baud
USB link. The experimental address probes were disabled. The only
laptop reader was the standalone serial recorder. Motor power was off.
The previous experiment probed both addresses during a reproduced
gap and had zero valid identity reads at 0x69.

### How to interpret the spare header pins

The operator reported that EDA, ECL, INT, NCS and FSYNC had no Uno
jumper. That does not establish their electrical state on the breakout.
The [MPU-6500 chip documentation, sections 4.1–4.2](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6500-datasheet2.pdf#page=19)
is a reference for the observed 0x70 identity. The exact breakout
schematic and onboard resistors are unverified.

* EDA and ECL usually expose the auxiliary bus. The host uses SDA and SCL.
* INT is an interrupt output. This firmware polls for IMU data.
* In the I²C reference circuit nCS is high at the sensor's I/O supply.
  The chip specification calls for unused FSYNC to be grounded.
  Check the board schematic or measure existing connections before
  adding jumpers. Do not apply Uno 5 V to these inputs.

Changing the serial baud rate affects the downstream host link.
It cannot repair a failed I²C transaction earlier in the chain. A
100 kHz bus trial already reproduced a 1,061 ms interval. Keep those
settings fixed while comparing harnesses. Moving the IMU to a Pi would
change bus hardware, pull-ups, sampling and timing all at once.

### Three motion runs with the replacement leads

![IMU timing and forward-axis specific force for three hand motion trials](../../assets/plots/imu-new-leads.png)

All **34,252 valid IMU samples** in the 343.85 s capture were 10 or 11 ms
apart on the Uno clock (99.61 Hz). There were no AA 56 fault events,
failed checksums, repeated six-axis values or timestamp resets. The reader
discarded one startup byte and stopped partway through the next packet.
Three laptop arrival intervals exceeded 15 ms, up to 27.75 ms. Each
corresponded to a 10 ms Uno interval.

| Window (seconds) | Samples | Main movement (s) | Peak °/s | Max Uno / laptop interval (ms) | Faults |
|---|---:|---:|---:|---:|---:|
| Rest 5–65 | 5,977 | — | 1.1 | 11 / 14.24 | 0 |
| Mixed 109–156 | 4,681 | 35.6 | 318.7 | 11 / 16.29 | 0 |
| Slower tilts 177–247 | 6,973 | 61.0 | 134.4 | 11 / 14.25 | 0 |
| Nose down and rolls 271–335 | 6,375 | 54.4 | 190.3 | 11 / 27.75 | 0 |

Main spans run from first to last angular speed above 1°/s within the
movement cluster, grouping pauses up to three seconds. The first span
was shorter than the intended 45 s. All three shared one boot. For a
strict repeat, run another timed motion test after a fresh start.

Run 3 reached −8.18 m/s² using the same ten-reading forward-axis mean
as the earlier experiment. In three separate excursions, 672 overlapping
groups out of 6,366 reached −5 m/s² or lower without a communication
failure. This addresses a specific weakness in the earlier repeats.
The direction alone did not reproduce the fault.

Both earlier secured-lead trials had a second-run outage (903 ms at
400 kHz, 1,061 ms at 100 kHz). Keep the new leads, 400 kHz and 115200
baud for the next full Indoor15 test. The results support a connection
problem but cannot identify an individual wire. Replacing all five also
changed connector seating and routing. Different hand movements, one
boot, idle motors and the absence of live VIO limit the conclusion.
This is a sensor continuity result, not an accuracy or driving test.

To reproduce the window measurements, run the following on the local
recording. Use the same analyzer on each prior file with its own windows.

```bash
for span in "5 65" "109 156" "177 247" "271 335"; do
  read -r start end <<< "$span"
  python3 tools/diagnostics/imu_report.py "$file" --start "$start" --end "$end"
done
```
