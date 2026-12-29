# Camera and IMU timing experiments

## 1. Establish the clock problem

Tested the stationary recording used in the [optimization log](../01-compute/optimizations.md) at revision 3d465ca. Run `python3 tools/diagnostics/timing_report.py /path/to/mcap_directory` to measure the streams without starting a ROS node. Subtract integer nanoseconds before converting to milliseconds.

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

The [IMU timeline](../../../openvio_slam/imu/timeline.py) is a bounded producer/consumer queue. The IMU subscriber enqueues integer timestamps and raw measurements. The image worker is the single owner of the filter. It waits up to 50 ms for a right bracket, integrates all complete intervals, then interpolates the final reading at the camera timestamp. The right sample stays queued for the next frame. Interpolated steps supply no extra stationary observations. The existing propagation rule is unchanged.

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

## 6. Measure residual delay from hand rotations

The December 20 router session used the same phone mounting throughout, 640×480 BGR8 images, the 15 FPS phone setting, and a roughly 100 Hz serial IMU. The operator turned the rigid assembly by hand. No motor commands were sent. Raw recordings stay local.

| Recording | IMU | Images | Image receipt minus header, median / P95 ms | Result |
|---|---:|---:|---:|---|
| Original baseline 093621 | 6,791 | 1,006 | 1490.65 / 1511.12 | Insufficient sustained rotation |
| Synchronized hotspot 104517 | 6,292 | 865 | 109.14 / 321.83 | Insufficient rotation |
| Router stationary 184332 | 11,743 | 1,654 | 86.89 / 132.11 | Insufficient rotation |
| First turns 184732 | 7,272 | 1,039 | 82.80 / 124.01 | 881 tracked image pairs |
| Independent turns 185113 | 6,278 | 890 | 82.93 / 133.66 | 885 tracked image pairs |

Every in-span odometry header in the router stationary bag matched an image header (1,654/1,654). The three controls all failed the motion check as intended. The legacy baseline cannot validate the physical delay. Its wall-clock error belongs to a different timestamp pipeline.

### Reproduce the measurement

Record /image, /camera_info and /imu with the synchronized phone page. Start and finish at rest. Use a rigid mounting, a well-lit static scene, distant features, different rotation speeds, brief stops and reversals. Multiple independent rotation axes are needed to estimate the mounting orientation. Keep translation small. Use two different sequences. From a ROS 2 shell in the checkout, run the following commands with the two bag directories.

```bash
python3 tools/estimate_time_offset.py "$FIRST" --output /tmp/turn_fit.json
python3 tools/estimate_time_offset.py "$REPEAT" --reference /tmp/turn_fit.json
python3 tools/estimate_time_offset.py "$REPEAT"
```

The [offline estimator](../../../tools/estimate_time_offset.py) uses forward/backward optical flow, undistorts tracked points and fits a proper rotation from current bearings into previous bearings. Dividing the rotation vector by frame duration gives an average camera angular rate. This is an approximation for small increments. Translation, nearby objects, motion blur, rolling shutter and incorrect intrinsics can all bias it.

The sign convention is **IMU time = image header + offset**. For each trial shift from −250 to +250 ms, integrate the piecewise-linear gyro signal over the shifted image interval, then divide by the interval length. All candidates use the same pairs. Intervals crossing IMU gaps over 50 ms are excluded. The first part of the motion determines the camera-to-IMU rotation R_IC and the shift by minimizing a robust angular-rate loss (Huber threshold 0.12 rad/s) with an SVD rotation fit. The second part uses the frozen rotation. A guard interval separates the two. The reported RMS and median errors use unweighted Euclidean vector residuals. The reference mode freezes both parameters.

Low excitation, unreliable tracks, ambiguous or boundary minima, disagreement over 15 ms between halves, and lack of validation gain prevent a successful calibration. A weak second singular value suppresses the mounting matrix. These thresholds are screening rules. The 1 ms search step does not establish 1 ms accuracy.

### Results

The first fit selected **−47 ms** using 365 pairs. The later turns favored −48 ms. We froze −47 ms and R_IC before scoring the independent recording. Re-fitting the repeat afterward gave −53 ms with a −51 ms validation minimum. Its weaker second axis did not support a new mounting matrix.

| Evaluation set | Pairs | RMS at 0 → −47 ms, rad/s | Median at 0 → −47 ms, rad/s | RMS reduction |
|---|---:|---:|---:|---:|
| First fit | 365 | 0.2604 → 0.2358 | 0.1461 → 0.0893 | 9.5% |
| Later turns | 362 | 0.2951 → 0.2438 | 0.1422 → 0.0686 | 17.4% |
| Independent recording | 852 | 0.1205 → 0.1049 | 0.0636 → 0.0291 | 12.9% |

The independent median fell by 54.2%. The negative sign means that the image corresponds to earlier IMU data. This is an effective difference between the two sensor pipelines, including their time references and filtering. The approximately 83 ms arrival delay measures something different. A new phone, browser, mounting or capture timing mode warrants a fresh test.

The independent zero-shift RMS rose to 0.5383 rad/s when the identity matrix from the uncalibrated configuration replaced the first rotation fit. The estimated orientation is about 177° from identity. This is strong evidence of a mounting convention problem. The estimate does not recover the camera translation, and these tests have no external position or attitude ground truth. Keep the mounting result experimental until the estimator and TF conventions agree.

## 7. Apply the correction once and replay the filter

The startup-only ROS parameter `camera_time_offset_ms` defaults to **0.0**. For this particular mounting and capture path, the experimental launch argument is `camera_time_offset_ms:=-47.0`. The image worker adds the signed offset in integer nanoseconds before integration. The same corrected stamp goes to initialization, frame processing, odometry, TF and the path. Raw image headers are preserved. A negative offset consumes more of the 500 ms freshness budget. Positive offsets may require waiting for future samples.

With the installed estimator on a separate ROS domain, a 16 s playback of the repeat supplied only the image, calibration and IMU topics. The observer saw 228 images, 161 odometry messages and 161 transforms. All 161 odometry and TF stamps equaled a recorded image stamp minus exactly 47,000,000 ns. Use `tools/diagnostics/timing_report.py BAG --camera-shift-ms -47` to check a bag recorded with that correction enabled.

The original stationary replay with the same +1400 ms offline workaround as section 4 reproduced 1,004 processed images, 950 initialized states and 2.285 mm peak position magnitude. In the router stationary control, zero and −47 ms produced 12.08 and 6.26 mm respectively. These runs accepted no visual corrections and differed by one startup image. They provide regression checks only.

### Rotational replay before correcting clone covariance

Use the first rotation fit as a common reference for converting tracked camera rotations to IMU axes. For two consecutive images, compare that rotation with the relative attitude from the two VIO states, using the rotation angle of the difference. Match original image nanoseconds across all traces and intersect valid pairs. This is an internal consistency check because both methods see the same images. It cannot establish absolute orientation, metric scale or position error.

| Recording | R_IC in filter | Shift ms | RMS ° per pair | Median ° per pair | Accepted features | Peak position magnitude m |
|---|---|---:|---:|---:|---:|---:|
| First | Identity | 0 | 1.096 | 0.558 | 53 | 3.233 |
| First | Identity | −47 | 0.938 | 0.292 | 48 | 4.212 |
| First | Fitted | 0 | 1.129 | 0.557 | 43 | 3.442 |
| First | Fitted | −47 | 0.925 | 0.292 | 50 | 2.612 |
| Repeat | Identity | 0 | 0.653 | 0.286 | 58 | 1.145 |
| Repeat | Identity | −47 | 0.643 | 0.144 | 63 | 1.359 |
| Repeat | Fitted | 0 | 0.554 | 0.289 | 133 | 1.290 |
| Repeat | Fitted | −47 | 0.543 | 0.154 | 129 | 0.957 |

The first replay had 827 common tracked intervals and the repeat had 832. The warm-up gives the shifted and unshifted runs IMU history at the first image. Different initialization times and one missing right bracket in the zero-shift repeat still changed frame counts. Each run reached its accepted target stamps with zero cursor error. The first recording also contributed to the reference fit, so give the repeat more weight.

Timing alone improved median angular agreement and increased peak estimated position on both runs with identity mounting. The system reported a scale fallback on all motion replays. The [initializer](../../../openvio_slam/imu/initializer.py) calls least squares without constructing the design matrix or right-hand side, then catches the exception and assumes scale 1.0. The peak values describe estimator behavior. Treating them as position errors would require ground truth.

### Reproduce the comparison

Use the first fit from section 6 and run the commands for each recording. The temporary YAML changes only the rotation and leaves the assumed translation untouched. The source checkout and the package configuration remain unchanged.

```bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=87
python3 - <<'PY'
import json
from pathlib import Path
import yaml
cfg = yaml.safe_load(Path("config/extrinsic.yaml").read_text())
cfg["extrinsic"]["R_IC"] = json.loads(Path("/tmp/turn_fit.json").read_text())["R_IC"]
Path("/tmp/turn_mount.yaml").write_text(yaml.safe_dump(cfg))
PY
for bag in "$FIRST" "$REPEAT"; do
  out=$(mktemp -d)
  for shift in 0 -47; do
    python3 tools/benchmark_vio.py "$bag" "$out/identity_$shift.npz" \
      --camera-shift-ms "$shift" --warmup-ms 250
    python3 tools/benchmark_vio.py "$bag" "$out/fitted_$shift.npz" \
      --camera-shift-ms "$shift" --warmup-ms 250 --extrinsic-yaml /tmp/turn_mount.yaml
  done
  python3 tools/diagnostics/rotation_report.py "$bag" /tmp/turn_fit.json "$out"/*.npz
done
```

## 8. Correct the camera covariance during state augmentation

[Section 7](#7-apply-the-correction-once-and-replay-the-filter) reports commit ff1a86c. Those experiments exposed a separate error in [camera state augmentation](../../../openvio_slam/estimator/state.py). The nominal rotation is `R_GC = R_GI R_IC`, with R_IC mapping camera coordinates into the IMU frame. Both the IMU and camera store a local rotation error applied on the right. The old covariance calculation passed the IMU rotation error directly to the camera and used a world-frame lever-arm derivative.

For a small IMU error δ, differentiate `R_GI Exp(δ) R_IC` and `p_GI + R_GI Exp(δ) p_IC`. Moving the rotation error to the right of R_IC expresses it in camera axes. The resulting blocks of the augmentation Jacobian are

```text
dθ_C / dθ_I = R_ICᵀ
dp_GC / dθ_I = −R_GI [p_IC]×
dp_GC / dp_GI = I
```

A [central finite-difference test](../../../tests/unit/test_msckf_propagation.py) perturbs the nominal pose through the filter's own error injection and compares the entire augmented covariance, including cross terms with an earlier camera. Before the change, 288 of 729 entries differed at absolute tolerance 1e−8. The corrected derivative passed. The software suite passed 62 tests, excluding the serial hardware script.

The original +1400 ms stationary baseline replay reproduced every nominal state, image time and feature decision exactly. The IMU covariance block was identical. The full covariance equality check failed as expected because the camera blocks changed, with a maximum absolute change of 0.005012. A stationary bag with zero accepted visual features cannot validate those cross terms by position drift alone.

### Replays with the corrected Jacobian

Repeat the section 7 commands on this revision. The same 827 and 832 image intervals remain available for comparison.

| Recording | R_IC in filter | Shift ms | RMS ° per pair | Median ° per pair | Accepted features | Peak position magnitude m |
|---|---|---:|---:|---:|---:|---:|
| First | Identity | 0 | 1.100 | 0.560 | 53 | 3.280 |
| First | Identity | −47 | 0.942 | 0.292 | 47 | 4.186 |
| First | Fitted | 0 | 1.241 | 0.564 | 61 | 3.559 |
| First | Fitted | −47 | 1.004 | 0.296 | 72 | 2.556 |
| Repeat | Identity | 0 | 0.653 | 0.285 | 79 | 1.236 |
| Repeat | Identity | −47 | 0.665 | 0.148 | 122 | 1.516 |
| Repeat | Fitted | 0 | 0.869 | 0.302 | 181 | 1.188 |
| Repeat | Fitted | −47 | 0.693 | 0.144 | 125 | 1.096 |

All eight final covariance matrices were symmetric and positive semidefinite to 1e−12 tolerance. The corrected Jacobian follows the filter's error convention, but some angular scores got worse. With identity mounting on the repeat, shifting the camera time reduced median angular disagreement by 48%, while RMS increased slightly. With fitted mounting on the same repeat, the shift reduced RMS by 20% relative to zero shift with that mounting. Both shifted RMS values were worse than the identity zero-shift run. More accepted tracks alone are a poor guide to accuracy.

For reference, the first fit produced the following approximate R_IC, rounded for display. The replays used the full precision JSON. The repeat provided only a partial independent check of orientation because it was dominated by a single axis.

```text
 0.088233   0.037599   0.995390
-0.031983  -0.998665   0.040557
 0.995586  -0.035414  -0.086913
```

### Where the large discrepancies enter

The repeat contains a useful counterexample. In the 73.4 ms interval ending 31.156 s after the first IMU stamp, the integrated gyro magnitude was 1.54° and tracked rays gave 1.58°. With the fitted mount and −47 ms, the two published orientations differed by 7.43°. Instrumenting the visual Kalman update isolated a correction of **8.93° and 0.164 m** within that frame. The previous and current estimates include different information, so a correction can also compensate accumulated errors. These values alone cannot distinguish a valid delayed correction from inconsistent visual constraints.

To inspect a repeat, append `--trace-updates` to a section 7 benchmark command. Look for raw image stamp 1797772897078201660 in the local repeat. With the identity mount and −47 ms, another 6.57° correction occurred at 1797772892521801513. The diagnostic measures the state immediately before and after each visual update and adds replay overhead. Both instrumented trials reproduced the original state and covariance traces.

**Deployment decision.** Keep the time offset opt-in and the experimental mounting matrix out of the shared configuration. The timing measurement is repeatable on this setup, while end-to-end rotation and position results are mixed. Next, inspect the feature geometry, innovation and covariance at these frames, calibrate the full rigid transform consistently with TF, and replace the scale fallback. Validate translation and long-term drift against an independent measured path before relying on metric SLAM.
