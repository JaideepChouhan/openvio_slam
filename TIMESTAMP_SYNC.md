# Camera and IMU timing experiments

## 1. Establish the clock problem

Tested the stationary recording used in the [optimization log](OPTIMIZATION_LOG.md) at revision 3d465ca. Run `python3 tools/timing_report.py /path/to/mcap_directory` to measure the streams without starting a ROS node. Subtract integer nanoseconds before converting to milliseconds.

| Recorded quantity | Median ms | P95 ms |
|---|---:|---:|
| IMU interval | 9.999 | 13.235 |
| Absolute IMU interval error against nominal 10 ms | 0.134 | 7.770 |
| IMU receipt minus header | 0.542 | 3.055 |
| Decoded image receipt minus header | 1490.646 | 1511.120 |
| Latest received IMU header minus image header | 1483.785 | 1504.780 |

All 6,791 IMU and 1,006 image stamps increased, yet the clocks disagreed. The camera was stamped by the phone's wall clock near JPEG encoding. The Arduino counter was discarded and the host timestamped each serial packet as it was processed. The estimator used the latest state at processing time but labeled it with the image timestamp. The last row approximates the mismatch at arrival. ROS callback and feature processing time can add more delay.

The recording contains no phone clock exchanges or per-sample Arduino counters. A stationary scene cannot identify the physical exposure offset from motion. Do not subtract 1.484 s blindly on another device or network.

## 2. Map phone time into host time

On a trusted network with the existing ROS bridge on loopback port 9090, run `python3 tools/phone_relay.py LAPTOP_WIFI_IPV4` from this checkout. Use the printed HTTPS URL on the phone. The relay uses the existing local certificate and key under ~/certs. Restrict TCP 8443 to the phone in the host firewall. Restart the relay with the new address after changing networks. The page on port 8443 uses same-origin secure WebSockets for clock probes and the compressed camera topic. The legacy page on other ports does not perform this synchronization.

Each probe records browser monotonic send and receive times and a server wall timestamp. Estimate the host epoch at browser time zero as server time minus the browser midpoint. Prefer the minimum round-trip sample from the past 15 seconds, reject probes above 150 ms and pause publishing when no usable sample has arrived for 10 seconds. The first six probes run in quick succession, then about once per second. Path asymmetry can bias this estimate. The method assumes the ROS host uses system time.

Use browser frame capture metadata when provided, then presentation time, then the pre-encoding browser tick. Presentation and sampling are proxies for exposure. The page suppresses repeated timestamps and frames older than 500 ms. Check the data stream after switching networks. An ONLINE socket alone does not prove that frames are arriving.

## 3. Timestamp serial data at sample cadence

The firmware already includes the uint32 millisecond sample counter. The new publisher unwraps it, gives packets from a single USB read distinct timestamps, and fits host time from the most recent packet in each read. For 43 bytes at 115200 baud with 8N1 framing, subtract about 3.73 ms of wire time. Use the lowest observed offset over 100 reads and slew by at most 0.1 ms per read to follow oscillator drift without large jumps. The magnetometer shares the packet timestamp. Duplicate and backward samples are rejected. Wrap and reboot handling have separate tests. Diagnostics now report packets in the latest interval instead of dividing a lifetime count by two seconds.

The wire estimate omits the sensor read, filtering, internal sample phase, USB buffering and residual clock error. Arrival minus stamp includes those delays. This clock model requires a host using real time.

### First hotspot experiment

After switching networks, the old relay was bound to the retired address and UFW blocked the new connection. Restarting the relay on the current Wi-Fi address and using a source-restricted firewall rule restored camera delivery. The old estimator logged over 200 m of displacement during the outage. A disconnected camera cannot supply new visual constraints.

Captured 410 images and 2,806 IMU observations in a new local recording. The recorder reported six transport losses across the subscribed topics. Both recorded timestamp streams were strictly increasing.

| Timing proxy | Original median / P95 ms | New median / P95 ms |
|---|---:|---:|
| IMU interval | 9.999 / 13.235 | 10.000 / 10.100 |
| Absolute IMU interval error | 0.134 / 7.770 | 0.000 / 0.100 |
| Image receipt minus header | 1490.646 / 1511.120 | 107.632 / 294.361 |
| Latest IMU header at image receipt minus image header | 1483.785 / 1504.780 | 94.289 / 283.413 |

This comparison spans different networks and different camera stamp definitions. Receipt time includes scheduling, encoding and transport. The remaining delay motivates buffering. Applying a fixed 94 ms correction would still be wrong for many frames.
