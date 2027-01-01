"""Sequential MCAP replay. Run from the checkout root with ROS 2 sourced."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

# Use the same direct entry point as CMake, including for older checkouts.
root = Path.cwd()
sys.path[:0] = [str(root), str(root / "openvio_slam/ros")]
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ.setdefault("ROS_DOMAIN_ID", "87")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import cv2
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
import rosbag2_py as bag
from sensor_msgs.msg import Image, Imu, CameraInfo
from vio_node import OpenVIOSLAMNode


def load(node, path, warmup_ms=0, portrait_v7=False, camera=None):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id="mcap"),
                bag.ConverterOptions("", ""))
    types = {"/image": Image, "/imu": Imu, "/camera_info": CameraInfo}
    reader.set_filter(bag.StorageFilter(topics=list(types)))
    events = []
    first_imu = None
    while reader.has_next():
        topic, data, t = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic == "/camera_info":
            if camera is not None:
                k, d, size = camera
                if (msg.width, msg.height) != size:
                    raise ValueError("Profile resolution differs from bag")
                msg.k, msg.d = k.ravel(), d.tolist()
            if portrait_v7:
                from tools.estimate_time_offset import portrait_v7_k
                msg.k = portrait_v7_k(msg.k, msg.width, msg.height).ravel()
            node._camera_info_callback(msg)
        elif node._camera_ready:
            stamp = msg.header.stamp
            ns = stamp.sec * 10**9 + stamp.nanosec
            if topic == "/imu" and first_imu is None:
                first_imu = ns
            if topic == "/image":
                if warmup_ms and (first_imu is None or ns < first_imu + warmup_ms * 10**6):
                    continue
                if (msg.width, msg.height) != (node._camera_model.width, node._camera_model.height):
                    raise ValueError("Image resolution differs from camera model")
                if msg.encoding != "bgr8" or msg.step != 3 * msg.width:
                    raise ValueError("Expected packed BGR8")
                pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
                msg = (msg.header.stamp, pixels)
            events.append((t, topic, msg))
    return events


def bracket_live_images(events, camera_shift_ns, live_stamps):
    """Feed a recorded pose's right IMU bracket before its image.

    The live worker can wait for IMU callbacks. An offline single-thread
    replay cannot. Preserve both stream orders and never invent samples.
    Keep startup frames in arrival order, without borrowing future IMU.
    """
    from collections import deque

    pending = deque()
    latest = None
    allowed = set(live_stamps)
    for event in events:
        _, topic, msg = event
        if topic == "/imu":
            stamp = msg.header.stamp
            latest = stamp.sec * 10**9 + stamp.nanosec
            yield event
            while pending and pending[0][0] <= latest:
                yield pending.popleft()[1]
        else:
            stamp = msg[0]
            ns = stamp.sec * 10**9 + stamp.nanosec
            if ns > live_stamps[-1]:
                continue
            target = ns + camera_shift_ns
            if pending or (ns in allowed and (latest is None or latest < target)):
                pending.append((target, event))
            else:
                yield event
    if pending:
        raise ValueError("Missing right IMU bracket for recorded pose")


def batch_stats(tracks, covariance, variance):
    """Independent dense diagnostic before QR. Includes residuals removed by compression."""
    from scipy.stats import chi2
    h = np.vstack([x[0] for x in tracks])
    r = np.concatenate([x[1] for x in tracks])
    innovation = h @ covariance @ h.T + variance * np.eye(len(r))
    nis = float(r @ np.linalg.solve(innovation, r))
    return dict(tracks=len(tracks), dof=len(r), nis=nis, limit95=float(chi2.ppf(.95, len(r))))


def replay(node, events, camera_shift_ns=0, trace_updates=False, control=None, trace_zupt=False,
           trace_map=False, live_stamps=None, match_odom=False):
    if trace_zupt:
        from tools.zupt_report import StopTrace
        stop_trace = StopTrace(node)
    times = {"/imu": [], "/image": []}
    states, stamps, image_ns, decisions = [], [], [], []
    counters = dict(visual_batches=0, rejected_batches=0, limited_batches=0, fused_tracks=0)

    def collect_stats(filter_):
        for name in counters:
            counters[name] += getattr(filter_, name, 0)

    def instrument(filter_):
        # Keep tracking, projection and timestamp selection identical. The
        # controls only suppress the indicated state/covariance corrections.
        if control:
            filter_._visual_update = lambda h, r: False
            if control == "gyro":
                filter_.update_zero_velocity = lambda sigma: None
        original = filter_._process_features
        passed = []

        def observe(features):
            results = original(features)
            for feature, result in zip(features, results):
                decisions.append((feature.id, result is not None))
                if trace_updates and result is not None:
                    passed.append(result)
            return results

        filter_._process_features = observe
        if trace_updates:
            update = filter_.update_with_features

            def observe_update(features):
                passed.clear()
                before_r = filter_.state.R_GI
                before_p = filter_.state.p_GI.copy()
                before_bg = filter_.state.b_g.copy()
                prior = filter_.state.P.copy()
                limited = getattr(filter_, "limited_batches", 0)
                rejected = getattr(filter_, "rejected_batches", 0)
                update(features)
                if not passed:
                    return
                correction = cv2.Rodrigues(before_r.T @ filter_.state.R_GI)[0]
                print("visual correction", dict(
                    image_ns=original_ns, **batch_stats(passed, prior, filter_.meas_noise),
                    fused=getattr(filter_, "rejected_batches", 0) == rejected,
                    limited=getattr(filter_, "limited_batches", 0) != limited,
                    gyro_bias_change_rad_s=(filter_.state.b_g - before_bg).tolist(),
                    angle_deg=float(np.rad2deg(np.linalg.norm(correction))),
                    distance_m=float(np.linalg.norm(filter_.state.p_GI - before_p))))

            filter_.update_with_features = observe_update
        return filter_

    msckf = instrument(node._msckf)
    velocities = []
    filter_states, metric_active = [], []
    timeline = getattr(node, "_timeline", None)
    if hasattr(node, "_camera_offset_ns"):
        from openvio_slam.imu.timeline import camera_stamp
        if node._camera_offset_ns != camera_shift_ns:
            raise ValueError("Replay and ROS time corrections disagree")
    pacer = getattr(node, '_pacer', None)
    active, retained = [], []
    masked = 0
    if match_odom and live_stamps is None:
        raise ValueError("Matching odometry requires the live image stamps")
    if live_stamps is not None:
        if (live_stamps.ndim != 1 or len(live_stamps) < 2 or
                live_stamps.dtype.kind != 'i' or np.any(np.diff(live_stamps) <= 0)):
            raise ValueError("Expected ordered int64 camera stamps from live_trace")
        allowed = set(live_stamps)
        matched = 0
    if trace_map:
        if node._map_limits is None:
            raise ValueError("--trace-map requires map.admission in the profile")
        map_stamps, samples = [], []
        ray_stamps, rays, initial_depths = [], [], []

        def record_map(point, poses, observations):
            # Only completed frames precede this one in image_ns. Use raw
            # image stamps to match checkerboard observations, never bag time.
            for fid, xy in observations:
                age = node._frame_id - fid
                if not 0 <= age <= len(image_ns):
                    raise ValueError("No matching image for map observation")
                ray_stamps.append(image_ns[-age] if age else original_ns)
                rays.append(xy)
            rotation, center = poses[0]
            camera = node._camera_model
            z = (rotation.T @ (point-center))[2]
            initial_depths.append(z)
            uv = observations[0][1]
            map_stamps.append(ray_stamps[-len(poses)])
            samples.append([camera.cx+camera.fx*uv[0], camera.cy+camera.fy*uv[1], z, len(poses)])
            return len(samples)-1

        def revise_map(indices, ratios):
            for index, ratio in zip(indices, ratios):
                samples[index][2] *= ratio

        node._map_scale_trace = revise_map

        node._map_trace = record_map
    advance_ms, lags, residuals = [], [], []
    start = time.perf_counter()
    cpu = time.process_time()
    stream = bracket_live_images(events, camera_shift_ns, live_stamps) if match_odom else events
    for t, topic, msg in stream:
        tick = time.perf_counter()
        if topic == "/imu":
            node._imu_callback(msg)
        else:
            stamp, bgr = msg
            if pacer is not None and not pacer.accept(stamp):
                continue
            original_ns = stamp.sec * 10**9 + stamp.nanosec
            # Queue losses occur after source pacing. Leave the IMU stream
            # and the time outside the recorded pose interval untouched.
            if live_stamps is not None and live_stamps[0] <= original_ns <= live_stamps[-1]:
                if original_ns not in allowed:
                    masked += 1
                    continue
                matched += 1
            if timeline is not None:
                ns = original_ns + camera_shift_ns
                if hasattr(node, "_camera_offset_ns"):
                    stamp = camera_stamp(stamp, node._camera_offset_ns)
                else:
                    sec, nanosec = divmod(ns, 10**9)
                    stamp = type(stamp)(sec=sec, nanosec=nanosec)
                if not node._advance_to(stamp, timeout=0):
                    continue
                if trace_zupt:
                    stop_trace.finish_frame(timeline)
                advance_ms.append(1000 * (time.perf_counter() - tick))
                lags.append(timeline.lag_ns / 1e6)
                residuals.append(timeline.cursor - ns)
                if node._msckf is not msckf:
                    collect_stats(msckf)
                    msckf = instrument(node._msckf)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            node._process_frame(stamp, node._camera_model.undistort_image(gray))
            # Initialization itself does not publish /odom.
            if node._initialized and (not match_odom or node._frame_id > 0):
                sample = getattr(node, '_visual_sample', None)
                if sample is not None:
                    velocities.append(sample)
                active.append(node._feature_mgr.n_active)
                retained.append(node._map_pts_count)
                s = msckf.state
                stamps.append(t)
                image_ns.append(original_ns)
                raw = np.concatenate((s.p_GI, s.v_GI, s.q_GI, s.b_g, s.b_a))
                motion = getattr(node, '_motion', None)
                if getattr(node, '_metric_motion', False):
                    filter_states.append(raw.copy())
                    metric_active.append(motion is not None and motion.active)
                    if motion is not None:
                        raw[:3], raw[3:6], raw[6:10] = motion.position, motion.velocity, motion.quaternion
                states.append(raw)
        times[topic].append(1000 * (time.perf_counter() - tick))
    if match_odom and not np.array_equal(image_ns, live_stamps):
        raise ValueError("Replay does not reproduce live pose stamps. Check startup, pacing and IMU coverage")
    if live_stamps is not None and not matched:
        raise ValueError("No matching live pose stamps for this replay")
    seconds = time.process_time() - cpu
    elapsed = time.perf_counter() - start
    if timeline is not None:
        print("sync", dict(images=len(lags), rejects=dict(timeline.rejected),
                           resets=timeline.resets, shift_ns=camera_shift_ns))
        if lags:
            print("pre-alignment lag [median,p95] ms", np.percentile(lags, [50, 95]),
                  "max cursor error ns", np.max(np.abs(residuals)),
                  "IMU advance per frame [mean,p95] ms", np.mean(advance_ms),
                  np.percentile(advance_ms, 95))
        if any(residuals):
            raise AssertionError("Filter advanced to the wrong frame time")
    if not states or not decisions:
        raise RuntimeError("No initialized trajectory or feature candidates")
    data = dict(stamps=np.array(stamps), image_ns=np.array(image_ns), states=np.array(states),
                decisions=np.array(decisions), covariance=msckf.state.P)
    if filter_states:
        # covariance and update decisions still belong to the unmodified filter.
        data.update(filter_states=np.asarray(filter_states), metric_active=np.asarray(metric_active))
    if getattr(node, '_velocity_pub', None) is not None:
        data.update(
            velocity_ns=np.array([[s.start_ns, s.end_ns] for s in velocities],
                                 dtype=np.int64).reshape(-1, 2) - camera_shift_ns,
            visual_mps=np.array([s.body_mps for s in velocities]).reshape(-1, 3),
            depth_m=np.array([s.depth_m for s in velocities]),
            coherence=np.array([s.coherence for s in velocities]))
    data.update(active_tracks=np.asarray(active), map_retained=np.asarray(retained))
    if trace_map:
        node._map_trace = None
        node._map_scale_trace = None
        data.update(map_image_ns=np.asarray(map_stamps, dtype=np.int64),
                    map_ray_ns=np.asarray(ray_stamps, dtype=np.int64),
                    map_rays=np.asarray(rays, dtype=float).reshape(-1, 2),
                    map_initial_depth=np.asarray(initial_depths),
                    map_uv_depth_views=np.asarray(samples).reshape(-1, 4))
    if trace_zupt:
        data.update(stop_trace.arrays())
    for key in ("states", "covariance"):
        if not np.isfinite(data[key]).all():
            raise ValueError(f"Nonfinite {key}")
    collect_stats(msckf)
    print(json.dumps(dict(blas=os.environ["OPENBLAS_NUM_THREADS"], cv=cv2.getNumThreads(),
                          active_peak=max(active), map_peak=max(retained),
                          paced_out=pacer.skipped if pacer else 0, masked=masked,
                          input_s=(events[-1][0]-events[0][0])*1e-9, wall_s=elapsed,
                          cpu_s=seconds, samples=len(states), candidates=len(decisions),
                          accepted=int(data["decisions"][:, 1].sum()),
                          **counters,
                          peak_m=float(np.linalg.norm(data["states"][:, :3], axis=1).max()),
                          **{k: [len(v), np.mean(v), np.percentile(v, 95)]
                             for k, v in times.items()})))
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--camera-shift-ms", type=float, default=0.,
                        help="Add to image time once before alignment")
    parser.add_argument("--warmup-ms", type=int, default=0,
                        help="Skip early images for identical IMU coverage across offset trials")
    parser.add_argument("--slam-yaml", type=Path, help="Use an explicit slam.yaml for this replay")
    parser.add_argument("--extrinsic-yaml", type=Path, help="Use a different camera mount in replay")
    parser.add_argument("--control", choices=("no-visual", "gyro"),
                        help="Suppress visual corrections, and for gyro also skip zero velocity. "
                             "Use gyro only to evaluate attitude with planar constraints off.")
    parser.add_argument("--trace-zupt", action="store_true",
                        help="Save physical IMU timestamps, angular speeds and stop updates")
    parser.add_argument("--trace-updates", action="store_true",
                        help="Log each visual Kalman correction. Adds overhead to replay.")
    parser.add_argument("--cv", type=int, default=1)
    parser.add_argument("--portrait-v7", action="store_true",
                        help="Test old portrait canvas intrinsics on confirmed v7 bags only")
    parser.add_argument("--live-mask", type=Path,
                        help="Keep only images with a pose inside this live_trace span")
    parser.add_argument("--trace-map", action="store_true",
                        help="Save bounded sparse map observations for indoor_report.py")
    parser.add_argument("--rig-yaml", type=Path, help="Apply full profile to matching images")
    parser.add_argument("--match-odom", action="store_true",
                        help="Require the exact recorded pose sequence and allow its right IMU brackets")
    args = parser.parse_args()
    if args.match_odom and not args.live_mask:
        parser.error("--match-odom requires --live-mask from a continuous recording")
    camera = None
    if args.rig_yaml:
        if args.extrinsic_yaml or args.camera_shift_ms or args.portrait_v7:
            parser.error("Choose a full rig or separate camera/mount options")
        from openvio_slam.utils.rig import load_profile
        _, _, args.camera_shift_ms, k, d, size = load_profile(args.rig_yaml)
        args.extrinsic_yaml = args.rig_yaml
        camera = k, d, size
    live_stamps = None
    if args.live_mask:
        with np.load(args.live_mask, allow_pickle=False) as live:
            live_stamps = live["image_ns"]
    cv2.setNumThreads(args.cv)
    ros_args = ["--ros-args", "--log-level", "error",
                "-p", f"camera_time_offset_ms:={args.camera_shift_ms}"]
    if args.slam_yaml:
        ros_args += ["-p", f"slam_yaml:={args.slam_yaml.resolve(strict=True)}"]
    if args.extrinsic_yaml:
        ros_args += ["-p", f"extrinsic_yaml:={args.extrinsic_yaml.resolve(strict=True)}"]
    rclpy.init(args=ros_args)
    node = OpenVIOSLAMNode()
    try:
        data = replay(node, load(node, args.bag, args.warmup_ms, args.portrait_v7, camera),
                      round(args.camera_shift_ms * 1e6), args.trace_updates, args.control, args.trace_zupt,
                      args.trace_map, live_stamps, args.match_odom)
        np.savez(args.output, **data)
        if args.reference:
            with np.load(args.reference) as ref:
                for key in ("stamps", "decisions"):
                    np.testing.assert_array_equal(data[key], ref[key])
                for key in ("states", "covariance"):
                    print(key, "max absolute difference", np.max(abs(data[key] - ref[key])))
                    np.testing.assert_allclose(data[key], ref[key], atol=1e-9, rtol=1e-9)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
