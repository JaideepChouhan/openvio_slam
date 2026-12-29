# Uno IMU under hand motion · 28 December 2026

**Keep motor power off for further tests.** Moving this rig interrupted
the link between the Uno and the IMU even with the camera and VIO off.
Nine outages recovered automatically. The tenth stopped the stream.
The next milestone is reliable sensor delivery during motion.

![Angular speed and specific force with missing intervals shaded](../../assets/plots/imu-motion-faults.png)

## Isolate the failure

One reader recorded 115200 baud USB traffic from the Uno, without ROS,
the phone feed, motor commands or firmware changes. It kept the same
serial session through the first rest and motion tests. Opening this port
can reset the Uno. Its startup routine subtracts the mean of 1,000 gyro
readings. These are firmware outputs before ROS scaling, not ADC counts.

* **Before motion** the first 128 seconds contained 12,750 valid samples,
  all 10 or 11 ms apart on the Uno clock. A laptop interval of 25.05 ms
  corresponded to just 10 ms on the Uno. That is a delivery delay.
* **During motion** the operator alternated slow and quicker turns, tilts
  and translations by hand. From 128 s through the last packet at 174.553 s
  we received 3,563 samples. The nine completed gaps totalled 10.880 s
  between valid timestamps, about 10.790 s beyond normal spacing. The
  corresponding host intervals agreed within 0.71 ms. The last fault had
  no following sample for at least 43.4 s before the reader closed.
* **Serial integrity** across this first run was 16,313 data packets,
  ten firmware fault packets, zero failed XOR checks and one discarded
  startup byte. No consecutive samples repeated all six values. All
  magnetometer fields were zero, so there was no independent compass
  check of heading. An XOR check covers the serial payload only.
* **Recovery** reopening the port with the robot resting produced zero
  serial bytes over 58 s. The operator confirmed USB-only power and lit
  LEDs, then disconnected the laptop end for 10 s and reconnected it.
  The next session streamed again. A reset, power removal and connector
  movement are confounded in this comparison.

### What the controller reported

| Failed tick (ms) | First / retry | Last angular speed (°/s) | Interval between valid samples (ms) |
|---:|---:|---:|---:|
| 133994 | 5 / 5 | 82.54 | 286 |
| 160662 | 5 / 5 | 74.33 | 5796 |
| 167813 | 5 / 5 | 11.81 | 492 |
| 168365 | 5 / 5 | 13.48 | 968 |
| 169836 | 5 / 5 | 53.12 | 1416 |
| 171814 | 5 / 32 | 24.51 | 554 |
| 174547 | 5 / 5 | 17.08 | 593 |
| 176113 | 5 / 2 | 19.00 | 283 |
| 176758 | 5 / 5 | 44.08 | 492 |
| 177531 | 6 / 5 | 16.90 | Still silent when closed |

In the [Uno sketch](../../../firmware/robot_controller/robot_controller.ino), a failed
sample stops the motors and triggers a checked retry. The installed AVR
Wire library defines 5 as timeout and 2 as address NACK. The
[guard](../../../firmware/robot_controller/mpu_guard.h) defines 6 as short read and 32
as a range mismatch. The first nine faults timed out on the register
selection for the sample burst. The last returned a short read. Eight
retry probes timed out and one got an address NACK.

At tick 171814 the retry could read identity 0x70 and power 0x01, yet
the gyro and accelerometer range bytes were both 0x00. Expected range
bits were 0x18 and 0x10. This differs from FF placeholders left by
unsuccessful probes. The firmware rejected the inconsistent settings
and reinitialized. A sensor reset or bad register read could explain
the mismatch. The trace does not identify a loose connection, supply
dip, bus timing issue or defective module individually. Startup retries
are silent in this firmware, so the failed reopen cannot identify the
exact transaction that blocked startup.

### Were we exceeding the sensor range?

| Axis | X | Y | Z | Configured limit per axis |
|---|---:|---:|---:|---:|
| Peak absolute gyro (°/s) | 192.12 | 137.86 | 187.93 | 2000 |
| Peak absolute acceleration (g, including gravity) | 0.760 | 1.020 | 1.500 | 8 |

Peak vector speed was 205.28°/s. Valid samples never approached clipping.
Faults followed both slow and faster rotations. Speed during missing
intervals is unknown. Without a continuous record and an independent
motion reference, we cannot infer dynamic scale accuracy or reconstruct
the missing turns. Never integrate the last reading across these gaps.

## Rest comparison and calibration

These are two separate 60 s windows. The first includes a brief disturbance
near 79 s. The second follows a different startup and a slightly different
resting pose. The entire post-cycle run delivered 7,322 samples over 73.50 s,
zero firmware events and zero failed checksums. Recording ended partway
through the next packet. The largest laptop interval was 34.22 ms, with
an 11 ms maximum interval on the device.

| Measurement | Before, 25–85 s | After USB cycle, 5–65 s |
|---|---:|---:|
| Valid samples | 5,976 | 5,977 |
| Device Hz / max interval | 99.61 / 11 ms | 99.61 / 11 ms |
| Mean gyro XYZ (°/s) | −0.0022, −0.0068, −0.0163 | −0.0064, −0.0029, −0.0089 |
| Gyro sample SD XYZ (°/s) | 0.0558, 0.0653, 0.0444 | 0.0456, 0.0527, 0.0435 |
| Accelerometer sample SD XYZ (m/s²) | 0.0111, 0.0147, 0.0267 | 0.0097, 0.0107, 0.0155 |
| Norm of mean force, firmware (m/s²) | 10.4937 | 10.4947 |
| With publisher gain 0.9405 (m/s²) | 9.8694 | 9.8703 |
| With Indoor15 visual velocity calibration (m/s²) | 9.7512 | 9.7490 |
| Integrated gyro along estimated up | −0.97° | −0.56° |

The last two acceleration rows simulate the [publisher](../../../launch/openvio_slam.launch.py)
and the [local velocity profile](../../../config/indoor15.yaml) offline. Apply the
publisher gain first, subtract the fitted offset, then apply the local
gain. The resulting force is roughly 0.06 m/s² below the configured
9.81 in both holds. The global IMU calibration remains disabled. A single
rest orientation cannot separate all offsets and gains. Do not retune
from these two holds.

In the quieter initial 25–55 s interval the gyro SD was 0.0463, 0.0434,
0.0432°/s. Each axis occupied only six adjacent output levels, about
0.061°/s apart, consistent with 16.4 counts per °/s. This quantization
matters for very slow motion. It cannot account for the missing packets.

As a check, integrate the gyro over each 60 s window and compare the
predicted up direction with the mean acceleration direction in the final
three seconds. Using the startup corrections alone gave tilt discrepancies
of 0.487° and 0.416°. Subtracting an extra gyro mean from the first three
seconds changed them to 0.346° and 0.634°. Short-window bias subtraction
helped once and hurt once. This checks tilt only. The vertical integral in
the table is an approximate drift indicator, not a measured heading.
The [earlier replay](../../benchmarks/indoor15/dec-28.md) still shows a separate filter
issue where different image selections changed estimated bias on the
same gyro data.

## Next controlled test

1. Leave the motors disabled. With the rig fully unpowered, inspect and
   secure the IMU power, ground, SDA and SCL connections and strain relief.
   Record exactly what changed. Repeat the same rest and motion protocol
   with unchanged firmware.
2. If faults persist, measure the supply at the IMU and inspect the bus
   during the failure. Test one variable at a time, such as a known-good
   harness, then a lower bus clock, then a known-good module. The current
   sketch requests 400 kHz. No clock or firmware change was made here.
3. Proposed minimum before resuming powered trials: a 60 s rest and three
   independent 45 s motion runs without a firmware fault, checksum error,
   reset or device interval above 15 ms. Then repeat the full 15 FPS test.
   This is a screening criterion and cannot guarantee long-term reliability.

Larger queues and image smoothing cannot restore data the Uno never sent.
Keep the existing motor stop and estimator gap handling. The capture tool
is a separate diagnostic. None of its work runs in production on the Pi.

## Reproduce

Use a free serial port with motor power off and the chassis supported.
Leave the rig still at startup. Use a fresh directory per session. The
logger sends no command bytes. Capture requires pyserial. Offline analysis
uses NumPy, PyYAML for the profile and SciPy for the tilt check.

```bash
run=$(mktemp -d)
python3 tools/recording/imu_capture.py "$run" --port /dev/ttyUSB0 --seconds 240
# To stop early from another shell create an empty file named stop in the run directory.
python3 tools/diagnostics/imu_report.py "$run/chunks.bin"
# Replace these example times with known hold boundaries from this run.
python3 tools/diagnostics/imu_report.py "$run/chunks.bin" --start 25 --end 85 --hold config/indoor15.yaml
python3 tools/diagnostics/imu_report.py "$run/chunks.bin" --start 25 --end 85 --tilt config/indoor15.yaml
python3 -m pytest -q tests/unit/test_imu_report.py
```

Receipt time is the monotonic time after reading the final chunk of each
packet. Select windows relative to the first valid receipt. The report
lists fault records for the whole file first. Device intervals come from
unsigned 32-bit millisecond differences. A backwards clock jump other
than a wrap invalidates the interval for integration. The tool refuses
to integrate across missing data. If no valid packets return, retain
the session separately. The first experiment used a separate monotonic
stop timestamp. The final logger stores an end marker in the file.

Raw serial captures remain local. Offline verification on the committed
project plus these tools passed 227 Python tests, including five new
diagnostics tests, and the phone scheduler check. The direct hardware
protocol script was excluded.

## Compare wiring changes without losing the last fault

For each hand movement, keep the same continuous serial session and
select a receipt-time window with `--start` and `--end`. These are seconds
from the first valid sample, including the start and excluding the end.
Count AA 56 events independently from the AA 55 data. On the original
recording, `--start 128 --end 175` contains **ten fault records but only
nine long intervals**. The final fault has no following data sample.
Counting gaps alone would miss it. The selected window ends 0.447 s
after the last sample. The separate 43.4 s silence measurement above
extends to the actual end of observation.

Use `window_faults` for all faults and `window_failed_retries` for the
subset that triggered full recovery. Check the whole-file totals too.
`entry_dt_ms` covers the interval crossing into a window. `uncovered_end_s`
measures how far the last receipt falls short of a requested finite end.
It can include unrecorded time. Check the capture duration before
interpreting this as an outage.

Compare movement intensity on the received samples. The original window
had 3,050 of 3,563 samples above 10°/s and 137.08°/s at the 95th percentile
of angular speed. These are descriptive values, not targets for the
operator. Never infer the missing motion from a gap. This offline report
adds no work to the live estimator.
