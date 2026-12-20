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
