# Why stationary VIO lost its origin | 24 December 2026

## 1. Separate timestamp gaps from delayed delivery

A stationary robot still needs ordered measurements. A warning used to cover
three different cases. An IMU sample interval exceeded 50 ms, the 300-sample
IMU timeline overflowed, or the time between **accepted** camera frames
exceeded 500 ms. Each cleared the filter, path and map and restarted gravity
alignment. The USB publisher warns only after 150 ms without a valid packet.
That warning alone cannot explain where a gap started.

We recorded header time, wall time and monotonic receipt time for the phone
JPEG, decoded image, IMU and odometry. One live event had a **960 ms** header
gap on both image topics. The first JPEG took 1,110 ms to arrive after the
previous one. The decoded image arrived 37 ms later. VIO reset within 5 ms
of its arrival. The IMU continued near 100 Hz with no checksum errors.
Odometry went silent for **4,402 ms**. The camera gap was present upstream
of decoding. These logs cannot separate phone capture, network congestion
and relay delays before the JPEG topic.

We also saw 344 ms between IMU callbacks on the observer with just 10 ms
between consecutive sample timestamps. Late delivery can retain all the
measurements. Compare both clocks before changing a sensor threshold.

### Experiment A. Delay the consumer

Subscribe twice to the same live IMU with reliable KEEP_LAST queues. Stop
servicing those two subscriptions for a known interval, then compare
successive stamps over a shared span. This affects only the test process.

| Callback pause | Largest IMU interval, depth 10 | Largest IMU interval, depth 100 |
|---|---:|---:|
| 60 ms | 11.1 ms | 11.1 ms |
| 160 ms | 70.0 ms | 11.0 ms |
| 200 ms | 111.0 ms | 11.1 ms |
| 350 ms | 260.0 ms | 11.0 ms |

Values are maxima across two trials. At 100 Hz a 10-message history lasts
only about 100 ms. Even reliable transport can evict older unread samples.
VIO now requests 100 messages for its IMU subscription only. No camera queue
was enlarged. The timeline still requires both bounding IMU samples and
rejects the same physical gaps. Reset logs name the cause, duration and
counts. A subscriber gap alone cannot identify the physical device at fault.

A separate [benchmark instance](tools/benchmark_gaps.py) listened to live
stationary sensors. It ran the image worker and estimator, suppressed test
pose, TF and map output, and paused only its own ROS executor. Each trial
allowed five seconds after resuming. The earlier code was from `8807a75`.

| 200 ms executor pause | Resets in 3 trials | Longest odometry pauses by trial |
|---|---:|---|
| Original | 3 | 3,398 / 3,446 / 3,586 ms |
| Deeper IMU history | 0 | 254 / 214 / 271 ms |

Run from the checkout root with ROS sourced, a live camera and a stationary
rig. A second estimator adds load. Use the same sensor settings each time.

```sh
OPENBLAS_NUM_THREADS=1 python3 tools/benchmark_gaps.py --pause-ms 200 --trials 3
```
