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

## 4. Align filter time to camera time

The [IMU timeline](openvio_slam/imu/timeline.py) is a bounded producer/consumer queue. The IMU subscriber enqueues integer timestamps and raw measurements. The image worker is the single owner of the filter. It waits up to 50 ms for a right bracket, integrates all complete intervals, then interpolates the final reading at the camera timestamp. The right sample stays queued for the next frame. Interpolated steps supply no extra stationary observations. The existing propagation rule is unchanged.

An image without a bracket, out of order or over 500 ms behind the latest IMU is skipped. Non-increasing IMU timestamps are discarded. On overflow, an IMU gap above 50 ms or an image gap above 500 ms, the next valid frame restarts initialization and **resets the local origin**. Hold still during initialization. No new odometry is published during camera outages. Applications requiring continuous inertial-only prediction need a separate predictor. The incoming IMU count now measures enqueues. Image service time in sequential replay includes the inertial work. The live Avg field times the subsequent visual stage.

The replay checks the integration cursor against the target stamp. This is a software invariant and says nothing about absolute exposure accuracy. A synthetic 1 rad/s rotation with an IMU stream reaching 300 ms and images at 75 and 160 ms reproduced both analytical poses within 1e-12 radians. Using the latest IMU pose for the second image would have introduced 0.14 rad of angular error. Other tests cover repeated splits, missing brackets, duplicate samples, gaps and counter wrap.

### First live deployment

The initial live node kept the previous two-frame, 25 ms queue policy. A 60-second log interval processed 569 frames and dropped 286, about 33.5%. The battery-powered machine sampled around 800 MHz during part of this test. The timing fix moves propagation into the image worker. Input bursts and the increased per-frame work both matter. Queue drops are distinct from synchronization rejections.

### Replay results

| Bag and method | Images reaching visual stage | Initialized states | Peak displacement | Wall s |
|---|---:|---:|---:|---:|
| Original bag, 3d465ca arrival order | 1,006 | 951 | 2.049 mm | 21.90 |
| Original bag, explicit +1400 ms offline shift, aligned | 1,004 | 950 | 2.285 mm | 22.22 |
| First hotspot bag, 3d465ca arrival order | 410 | 348 | 2.914 mm | 10.84 |
| Same hotspot bag, aligned without shift | 398 | 347 | 2.577 mm | 6.77 |

The original bag lacks clock exchange data. Its raw skew exceeds the live freshness bound. The **+1400 ms** shift is an offline sensitivity experiment chosen to leave around 84 ms median transport lag, comparable to the new recording. It is neither a calibration nor a runtime default. Peak stationary displacement was slightly worse in that experiment. Runtime comparisons include changing background load, power conditions and different accepted frame counts.

On the hotspot recording, 398 of 410 frames had brackets, with 11 missing a right sample and one missing a left sample. No resets occurred. Median/P95 lag at accepted frames was 94.20/280.92 ms. The integration cursor reached each of those stamps with zero integer nanosecond difference. The original recording with the explicit shift also had zero cursor difference for all 1,004 accepted frames. Replay uses zero wait because the same thread supplies future IMU events. Neither stationary recording exercised accepted visual corrections. Both used the existing initializer fallback.

Run from the updated checkout with ROS sourced and an unused domain. The reference checkout uses its own replay harness. Keep the bags and traces outside git.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=87
out=$(mktemp -d)
git archive 3d465ca openvio_slam config tools/benchmark_vio.py | tar -x -C "$out"
# Set oldbag and newbag to absolute MCAP directory paths.
(cd "$out" && python3 tools/benchmark_vio.py "$oldbag" old.npz)
(cd "$out" && python3 tools/benchmark_vio.py "$newbag" new.npz)
python3 tools/benchmark_vio.py "$oldbag" "$out/shift.npz" --camera-shift-ms 1400
python3 tools/benchmark_vio.py "$newbag" "$out/aligned.npz"
```

## 5. Trade throughput against waiting time

The worker now allows up to six pending images, skips expired predecessors after 180 ms, invalidates visual stationary evidence across integration intervals above 200 ms and avoids serializing the full trajectory without subscribers. The 500 ms IMU freshness guard still applies. Queue wait starts at the ROS callback. It excludes the network, browser and upstream processing.

| Live measurement | Initial synchronized worker | Revised worker |
|---|---:|---:|
| Processed images in a 60 s counter interval | 569 | 763 |
| Image queue drops in that interval | 286 | 82 |
| Queue drop fraction | 33.45% | 9.70% |
| Recorded odometry messages | 592 | 795 |
| Odometry time span | 60.81 s | 63.90 s |
| Peak position magnitude in each stationary bag | 1.57 mm | 3.13 mm |

The revised interval also rejected one image for excessive lag and received 5,977 IMU callbacks over approximately 60 seconds. The first and last counters were sampled from periodic node diagnostics. Runs differed in Wi-Fi bursts and battery CPU frequency. The larger queue improved throughput at a cost. Sampled rolling P95 queue wait reached about 169 ms during the revised interval. The earlier sub-1% drop goal on mains power was missed here. This queue policy favors retaining usable image constraints. It is not a low-latency control guarantee.

The revised recording contained 6,292 IMU samples, 865 images and 795 odometry messages. All three timestamp streams increased strictly. The median/P95 image receipt minus stamp was 109.14/321.83 ms. Odometry receipt minus stamp was 247.51/481.39 ms. Therefore downstream control must account for delayed poses even with aligned filter time. Of 795 odometry headers, 36 preceded the recorded image span. Within that span 757 of 759 matched an image stamp exactly. Two had no matching recorded image. Header equality checks publication consistency only. The delayed-rotation test checks actual pose time.

### Remaining accuracy work

- The phone page estimates host time. Browser capture metadata, display scheduling, path asymmetry and IMU sensor filtering still leave unknown physical delay. A synchronized moving reference or a rotational calibration sequence is needed to estimate it.
- Static initialization assumes rest and still uses the existing fallback. After an outage or timestamp reset, stop the platform and reinitialize. A new origin is a discontinuity for downstream consumers.
- Hardware motion accuracy, long-term clock drift, high CPU contention and hotspot changes need separate trials. No motor commands were sent for this experiment. Do not infer a trajectory accuracy improvement from queue metrics or endpoint drift.
