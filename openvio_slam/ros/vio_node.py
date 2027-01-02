#!/usr/bin/env python3
"""
ros/vio_node.py — OpenVIO‑SLAM (Pi‑5 Optimised)
================================================

The image worker owns the filter. IMU callbacks enqueue samples, and each
frame consumes only the inertial interval ending at its camera timestamp.
"""
import os
from collections import deque

if __name__ == "__main__":
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image, Imu, CameraInfo, PointCloud2, PointField
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped, PoseStamped, Vector3Stamped
from tf2_ros import TransformBroadcaster

import numpy as np
import threading
import time
import cv2
import yaml
from pathlib import Path as FilePath
from openvio_slam.frontend.frame_queue import FrameQueue
from openvio_slam.frontend.limits import FramePacer, MapLimits

from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.map.triangulator import solve_dlt
from openvio_slam.frontend.orb_extractor import ORBExtractor
from openvio_slam.frontend.klt_tracker import KLTTracker
from openvio_slam.frontend.feature_manager import FeatureManager
from openvio_slam.frontend.undistortion import PinholeCameraModel
from openvio_slam.imu.accel import AccelCalibration
from openvio_slam.estimator.visual_velocity import VisualVelocity
from openvio_slam.estimator.attitude_anchor import AttitudeAnchor
from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.local_odometry import LocalOdometry
from openvio_slam.utils.quaternion import rot_to_quat
from openvio_slam.map.reference_tracks import ReferenceTracks
from openvio_slam.map.spatial_tracks import SpatialTracks
from openvio_slam.map.scale_refinement import ScaleRefinement
from openvio_slam.imu.timeline import ImuTimeline, camera_stamp
from openvio_slam.imu.initializer import VIOInitializer
from openvio_slam.constraints.zupt import ZUPTDetector
from openvio_slam.constraints.planar import PlanarConstraint

class OpenVIOSLAMNode(Node):
    _spatial = None
    _local = None

    def __init__(self):
        super().__init__('openvio_slam')
        self.get_logger().info("OpenVIO‑SLAM starting (Pi‑5 optimised)...")

        self._declare_parameters()
        config = self._load_config()
        self._sanity_check_noise(config['estimator'])

        self._initialized = False
        self._camera_ready = False
        self._prev_img = None
        self._frame_id = 0
        self._lock = threading.Lock()

        self._anchor_generation = None
        self._prev_kps = None

        # Map point storage – numpy ring buffer for zero‑copy publishing
        self._MAX_MAP_PTS = int(config.get('map', {}).get('max_map_points', 8000))
        self._map_points = np.empty((self._MAX_MAP_PTS, 3), dtype=np.float32)
        self._map_pts_count = 0
        self._map_lock = threading.Lock()  # separate lock for point cloud
        self._refiner = (ScaleRefinement(self._MAX_MAP_PTS, self._map_limits)
                         if self._refine_scale else None)
        self._map_scale_trace = None

        # Path for RViz
        self._path = Path()
        self._path.header.frame_id = 'odom'

        # Core SLAM components (initialised when camera info arrives)
        self._camera_model = None
        self._orb = ORBExtractor(config['frontend'])
        if self._spatial_mapping:
            self._spatial = SpatialTracks(config['frontend'], self._orb, self._map_limits.min_views,
                                          config['estimator']['window_size'])
        self._klt = KLTTracker()
        self._feature_mgr = None
        self._msckf = None
        self._velocity_observer = self._visual_sample = None
        self._motion = None
        self._retired_pts = None
        self._velocity_pub = None
        self._initializer = VIOInitializer(config['init'])
        self._zupt = ZUPTDetector(config['constraints'])
        self._planar = PlanarConstraint(config['constraints'])
        self._config = config

        # QoS: reliable communication
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, depth=10)

        # Subscribers
        self._sub_img = self.create_subscription(
            Image, '/image', self._image_callback, reliable_qos)
        # KEEP_LAST can evict unread messages even under RELIABLE delivery.
        # Reserve one second at 100 Hz for the small IMU messages only.
        self._sub_imu = self.create_subscription(
            Imu, '/imu', self._imu_callback, QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST, depth=100))
        self._sub_info = self.create_subscription(
            CameraInfo, '/camera_info', self._camera_info_callback, reliable_qos)

        # Publishers
        self._pub_odom = self.create_publisher(Odometry, '/odom', reliable_qos)
        if self._metric_motion and config['constraints']['confirm_stops']:
            self._pub_map_odom = self.create_publisher(Odometry, '/openvio/map_odom', reliable_qos)
            self._local = LocalOdometry()
        self._pub_pts = self.create_publisher(PointCloud2, '/openvio/map_points', reliable_qos)
        self._pub_path = self.create_publisher(Path, '/openvio/path', reliable_qos)
        self._tf_broadcaster = TransformBroadcaster(self)

        # Image worker with blocking queue (no busy‑wait)
        period = self._pacer.period_ns * 1e-9 if self._pacer else None
        self._img_queue = FrameQueue(capacity=6, burst_budget_s=.18, period_s=period)
        self._map_busy = self._map_static = 0
        self._img_worker = threading.Thread(target=self._image_worker, daemon=True)

        # Timers
        self._stats_timer = self.create_timer(5.0, self._print_stats)
        self._map_pub_timer = self.create_timer(0.5, self._timer_publish_map_points)

        self._frame_times = deque(maxlen=50)
        self._n_imu = 0

        # Real IMU dt tracking (replaces the old fixed dt=0.005 assumption)
        self._timeline = ImuTimeline()
        self._last_imu_t = None
        self._imu_dt_window = []   # rolling window for rate diagnostics

        # Optical flow is needed to distinguish steady translation from rest.
        self._last_visual_flow_px = 0.0
        self._visual_flow_valid = False
        self._zupt_visual_flow_thresh = config['constraints']['zupt_visual_flow_px_threshold']
        self._zupt_min_features = config['constraints']['zupt_min_features']
        self._last_zupt_applied = False   # for diagnostic logging in _print_stats

        # Circular-buffer write pointer for map points (replaces the old
        # "wipe to front" overflow behaviour)
        self._map_write_ptr = 0
        self._img_worker.start()

        self.get_logger().info("Waiting for /camera_info...")

    # ── Parameter handling ──────────────────────────────────────────────────
    def _declare_parameters(self):
        self.declare_parameter('window_size', 12)        # smaller for Pi 5
        self.declare_parameter('n_features', 400)        # balanced for speed
        self.declare_parameter('gyro_noise', 0.005)
        self.declare_parameter('accel_noise', 0.085)
        self.declare_parameter('extrinsic_yaml', 'config/extrinsic.yaml')
        self.declare_parameter('slam_yaml', 'config/slam.yaml')
        # Standalone playback can infer the raster from the first CameraInfo.
        # In a launch, reject a bridge that silently rescales the calibration.
        self._calib_size = (self.declare_parameter('calib_width', 0).value,
                            self.declare_parameter('calib_height', 0).value)
        offset_ms = self.declare_parameter(
            'camera_time_offset_ms', 0.0,
            ParameterDescriptor(read_only=True, description='Add to image time to obtain IMU time')
        ).value
        coast = self.declare_parameter(
            'max_camera_coast_s', 1.5,
            ParameterDescriptor(read_only=True, description='Maximum interval between accepted '
                                'frames with continuous IMU after initialization')
        ).value
        if not np.isfinite(coast) or coast < ImuTimeline.FLOW_TIMEOUT_NS * 1e-9:
            raise ValueError('max_camera_coast_s must be finite and at least 0.5 s')
        self._max_coast_ns = round(coast * 1e9)
        self._camera_recoveries = 0
        self._camera_offset_ns = round(offset_ms * 1e6)
        self.get_logger().info(f'Camera time correction {offset_ms:+.3f} ms')

    def _load_config(self) -> dict:
        """Keep default discovery, but never silently replace a named profile."""
        yaml_path = self.get_parameter('slam_yaml').value
        search_paths = [
            yaml_path,
            FilePath.home() / 'slam_ws/src/openvio_slam/config/slam.yaml',
            'config/slam.yaml',
        ]
        slam_cfg = {}
        for p in search_paths:
            try:
                with open(str(p), 'r') as f:
                    slam_cfg = yaml.safe_load(f) or {}
                self.get_logger().info(f"Loaded slam.yaml from {p}")
                break
            except FileNotFoundError:
                if p == yaml_path and yaml_path not in ('', 'config/slam.yaml'):
                    raise
                continue

        fe = slam_cfg.get('frontend', {})
        es = slam_cfg.get('estimator', {})
        im = slam_cfg.get('imu', {})
        co = slam_cfg.get('constraints', {})
        it = slam_cfg.get('init', {})
        ma = slam_cfg.get('map', {})

        self._map_trace = None  # Optional offline benchmark callback
        phase = fe.get('phase_reference', 'first_image')
        if phase not in ('imu', 'first_image') or (phase == 'imu' and 'camera_hz' not in fe):
            raise ValueError("Use phase_reference first_image or imu with camera_hz")
        self._imu_phase = phase == 'imu'
        self._pacer = FramePacer(fe['camera_hz']) if 'camera_hz' in fe else None
        self._map_limits = MapLimits(**ma['admission']) if 'admission' in ma else None
        if self._map_limits and self._map_limits.min_views > es.get('window_size', 12):
            raise ValueError('Map min_views exceeds the clone window')
        if int(ma.get('max_map_points', 8000)) < 1:
            raise ValueError('Map capacity must be positive')
        profile = im.get('accel_calibration')
        self._accel_calibration = None if profile is None else AccelCalibration(profile)
        local = es.get('visual_velocity_accel_calibration')
        if local is not None and profile is not None:
            raise ValueError('Choose either global or observer-only accelerometer calibration')
        self._velocity_calibration = None if local is None else AccelCalibration(local)
        self._metric_motion = es.get('metric_motion', False)
        if type(self._metric_motion) is not bool or (self._metric_motion and
                (es.get('visual_velocity') is not True or not self._map_limits)):
            raise ValueError('metric_motion requires visual_velocity and map admission limits')
        self._anchor_enabled = es.get('attitude_anchor', False)
        if type(self._anchor_enabled) is not bool or (self._anchor_enabled and not self._metric_motion):
            raise ValueError('attitude_anchor requires metric_motion')
        self._position_anchor = es.get('position_anchor', False)
        if type(self._position_anchor) is not bool or (self._position_anchor and not self._anchor_enabled):
            raise ValueError('position_anchor requires attitude_anchor')
        self._align_heading = es.get('align_heading', False)
        if type(self._align_heading) is not bool or (self._align_heading and not self._position_anchor):
            raise ValueError('align_heading requires position_anchor')
        self._view_recovery = es.get('view_recovery', False)
        if type(self._view_recovery) is not bool or (self._view_recovery and not self._position_anchor):
            raise ValueError('view_recovery requires position_anchor')
        if type(ma.get('spatial_tracks', False)) is not bool:
            raise ValueError('spatial_tracks must be boolean')
        self._spatial_ranking = ma.get('spatial_ranking', 'grid')
        if self._spatial_ranking not in ('grid', 'contrast_motion'):
            raise ValueError('spatial_ranking must be grid or contrast_motion')
        self._spatial_mapping = self._metric_motion and ma.get('spatial_tracks', False)
        if type(ma.get('reference_tracks', False)) is not bool:
            raise ValueError('reference_tracks must be boolean')
        # Historical replay profiles switch view recovery off for ablations.
        self._reference_mapping = self._view_recovery and ma.get('reference_tracks', False)
        if type(ma.get('refine_scale', False)) is not bool:
            raise ValueError('refine_scale must be boolean')
        self._refine_scale = self._metric_motion and ma.get('refine_scale', False)
        self._scale_ramp = es.get('visual_velocity_scale_ramp', False)
        if type(self._scale_ramp) is not bool:
            raise ValueError('visual_velocity_scale_ramp must be boolean')
        self._velocity_block_s = float(es.get('visual_velocity_block_s', .7))
        if not .25 <= self._velocity_block_s <= 2.:
            raise ValueError('Invalid visual_velocity_block_s')
        self._startup_s = es.get('visual_velocity_startup_s')
        if self._startup_s is not None and (type(self._startup_s) not in (int, float) or
                                             not .25 <= self._startup_s <= self._velocity_block_s):
            raise ValueError('Invalid visual_velocity_startup_s')
        gyro_noise = im.get('gyro_noise', self.get_parameter('gyro_noise').value)
        return {
            'frontend': {
                'n_features':     fe.get('n_features', self.get_parameter('n_features').value),
                'max_active':     fe.get('max_active'),
                'grid_rows':      fe.get('grid_rows', 4),
                'grid_cols':      fe.get('grid_cols', 5),
                'min_features':   fe.get('min_features', 200),
                'min_track_length': fe.get('min_track_length', 2),
                'fast_threshold': fe.get('fast_threshold', 20),  # higher = faster
                'scale_factor':   fe.get('scale_factor', 1.2),
                'n_levels':       fe.get('n_levels', 8),
            },
            'estimator': {
                'window_size':       es.get('window_size', self.get_parameter('window_size').value),
                'pixel_noise':       es.get('pixel_noise', 1.0),
                'chi2_threshold':    es.get('chi2_threshold', 0.95),
                'attitude_confidence': es.get('attitude_confidence', 0.99),
                'gyro_noise':        gyro_noise,
                'static_gyro_noise': im.get('static_gyro_noise', gyro_noise),
                'accel_noise':       im.get('accel_noise', self.get_parameter('accel_noise').value),
                'gyro_bias_walk':    im.get('gyro_bias_walk', 0.0002),   # was 0.0001 - typical phone IMU
                'accel_bias_walk':   im.get('accel_bias_walk', 0.0015), # was 0.221 - that default was ~100x too high
                'gravity':           im.get('gravity', 9.81),
                'force_at_endpoint': im.get('force_at_endpoint', False),
            },
            'constraints': {
                'gravity': im.get('gravity', 9.81),
                'rest_bias_s': co.get('rest_bias_s'),
                'confirm_stops': co.get('confirm_stops', False),
                'zupt_quiet_rate': co.get('zupt_quiet_rate', .05),
                'zupt_steady_band': co.get('zupt_steady_band', .005),
                'zupt_max_rate': co.get('zupt_max_rate', .5),
                'zupt_quiet_force': co.get('zupt_quiet_force', .10),
                'zupt_dwell_s': co.get('zupt_dwell_s', .20),
                'zupt_release_s': co.get('zupt_release_s', .08),
                'zupt_gyro_var_threshold':      co.get('zupt_gyro_var_threshold', 0.01),
                'zupt_noise':                   co.get('zupt_noise', 0.01),
                'planar_enabled':               co.get('planar_enabled', True),
                'planar_vz_noise':               co.get('planar_vz_noise', 0.05),
                'planar_roll_noise':             co.get('planar_roll_noise', 0.01),
                'planar_pitch_noise':            co.get('planar_pitch_noise', 0.01),
                'zupt_visual_flow_px_threshold': co.get('zupt_visual_flow_px_threshold', 1.0),
                'zupt_min_features':             co.get('zupt_min_features', 15),
            },
            'init': {
                'static_init_duration': it.get('static_init_duration', 2.0),
                'static_max_rate': it.get('static_max_rate', .05),
                'min_parallax_deg':     it.get('min_parallax_deg', 1.5),  # relaxed
                'condition_on_gravity':  it.get('condition_on_gravity', False),
                'static_max_accel_std': it.get('static_max_accel_std', .10),
                'gravity':              im.get('gravity', 9.81),
            },
            'map': {
                'max_map_points':  ma.get('max_map_points', 8000),
                'cull_found_ratio': ma.get('cull_found_ratio', 0.15),
            },
            'visual_velocity': es.get('visual_velocity', False) is True,
            'loop_closure': slam_cfg.get('loop_closure', {}),
            'extrinsic': {'R_IC': np.eye(3), 'p_IC': np.zeros(3)},
        }

    def _load_extrinsic_yaml(self) -> dict:
        """Load calibrated extrinsic.yaml, fallback to identity."""
        yaml_path = self.get_parameter('extrinsic_yaml').value
        search_paths = [
            yaml_path,
            str(FilePath.home() / 'slam_ws/src/openvio_slam/config/extrinsic.yaml'),
            'config/extrinsic.yaml',
        ]
        for p in search_paths:
            try:
                with open(p, 'r') as f:
                    data = yaml.safe_load(f)
                ext = data.get('extrinsic', data)
                R_IC = np.array(ext['R_IC'], dtype=np.float64).reshape(3, 3)
                p_IC = np.array(ext['p_IC'], dtype=np.float64).ravel()
                placeholder = (data.get('calibration_info') or {}).get('n_frames_used') == 0
                if placeholder:
                    self.get_logger().warn(
                        f"Uncalibrated mount in {p}. Visual attitude limiter disabled.")
                else:
                    self.get_logger().info(f"Extrinsic loaded: {p}")
                return {'R_IC': R_IC, 'p_IC': p_IC, 'placeholder': placeholder}
            except Exception:
                continue
        self.get_logger().warn("Missing mount. Using identity with visual attitude limiter disabled.")
        return {'R_IC': np.eye(3), 'p_IC': np.zeros(3), 'placeholder': True}

    def _sanity_check_noise(self, est_cfg: dict):
        """Warn loudly if loaded IMU noise parameters look physically wrong.
        These are common copy-paste / units bugs (e.g. an Allan-variance
        script outputting variance instead of std-dev, or a stray 100x
        scale factor) and they are a leading cause of 'noisy trajectory'
        symptoms, since they let the filter's bias states wander freely."""
        warnings = []
        if est_cfg['accel_bias_walk'] > 0.01:
            warnings.append(
                f"accel_bias_walk={est_cfg['accel_bias_walk']:.6f} is unusually high "
                f"(typical phone/MEMS grade is ~1e-3 to 1e-4 m/s^3/sqrt(Hz)). This lets "
                f"the accelerometer bias estimate swing freely and is a likely source of "
                f"a noisy, jittery trajectory. Re-run imu_noise_calibration.py and check units.")
        if est_cfg['gyro_bias_walk'] > 0.001:
            warnings.append(
                f"gyro_bias_walk={est_cfg['gyro_bias_walk']:.6f} is unusually high "
                f"(typical is ~1e-4 to 1e-5 rad/s^2/sqrt(Hz)).")
        if est_cfg['accel_noise'] > 0.5:
            warnings.append(f"accel_noise={est_cfg['accel_noise']:.6f} looks high for a phone IMU.")
        if est_cfg['gyro_noise'] > 0.05:
            warnings.append(f"gyro_noise={est_cfg['gyro_noise']:.6f} looks high for a phone IMU.")
        for w in warnings:
            self.get_logger().warn(f"⚠️  CONFIG SANITY CHECK: {w}")

    # ── Callbacks ────────────────────────────────────────────────────────────
    def _camera_info_callback(self, msg: CameraInfo):
        if self._camera_ready:
            return
        if self._calib_size != (0, 0) and (msg.width, msg.height) != self._calib_size:
            self.get_logger().warn(
                f"CameraInfo {msg.width}×{msg.height} differs from calibration "
                f"{self._calib_size}. Check phone and launch profiles.",
                throttle_duration_sec=2.)
            return

        cam_config = {
            'fx': msg.k[0], 'fy': msg.k[4],
            'cx': msg.k[2], 'cy': msg.k[5],
            'dist': list(msg.d) if msg.d else [0, 0, 0, 0, 0],
            'width': msg.width, 'height': msg.height,
        }
        extrinsic = self._load_extrinsic_yaml()

        self._camera_model = PinholeCameraModel(cam_config)
        self._feature_mgr = FeatureManager(self._config['frontend'], self._camera_model)
        self._msckf = MSCKF(self._config['estimator'], self._camera_model, extrinsic)
        self._mount_ready = not extrinsic['placeholder']
        if self._config['visual_velocity']:
            if extrinsic['placeholder']:
                self.get_logger().warn("Skipping visual velocity without a calibrated mount.")
            else:
                self._velocity_pub = self.create_publisher(
                    Vector3Stamped, '/openvio/visual_velocity', 1)

        self._camera_ready = True
        self.get_logger().info(
            f"✅ Camera initialised: {cam_config['width']}×{cam_config['height']} "
            f"fx={cam_config['fx']:.1f} fy={cam_config['fy']:.1f}")
        self.get_logger().info("Hold robot stationary with a fixed textured view for initialization.")

    def _imu_callback(self, msg: Imu):
        if not self._camera_ready:
            return
        gyro = np.array([msg.angular_velocity.x,
                         msg.angular_velocity.y,
                         msg.angular_velocity.z])
        accel = np.array([msg.linear_acceleration.x,
                          msg.linear_acceleration.y,
                          msg.linear_acceleration.z], dtype=float)
        if self._accel_calibration is not None:
            self._accel_calibration.apply_in_place(accel)

        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self._timeline.add(ns, gyro, accel):
            if self._last_imu_t is None and self._pacer is not None and self._imu_phase:
                # Raw host-clock grid. Apply camera calibration only at integration.
                self._pacer.anchor(ns)
            if self._last_imu_t is not None:
                self._imu_dt_window.append((ns - self._last_imu_t) * 1e-9)
                if len(self._imu_dt_window) > 100:
                    self._imu_dt_window.pop(0)
            self._last_imu_t = ns
            self._n_imu += 1

    def _restart_after_gap(self):
        reason, gap_ns = self._timeline.last_reset
        self.get_logger().warn(
            f"Sensor gap: {reason} {gap_ns / 1e6:.1f}ms, "
            f"resets={dict(self._timeline.reset_counts)}. "
            "Resetting VIO origin. Hold the robot still.")
        self._initialized = False
        self._frame_id = 0
        self._prev_img = self._prev_kps = None
        self._anchor_generation = None
        self._velocity_observer = self._visual_sample = None
        self._motion = None
        if self._local is not None:
            self._local = LocalOdometry()
        self._retired_pts = None
        self._initializer = VIOInitializer(self._config['init'])
        self._zupt = ZUPTDetector(self._config['constraints'])
        self._visual_flow_valid = self._last_zupt_applied = False
        if self._spatial is not None:
            self._spatial.clear()
        self._path.poses.clear()
        self._frame_times.clear()
        with self._map_lock:
            self._map_pts_count = self._map_write_ptr = 0
            if self._refiner is not None:
                self._refiner.clear()
        self._feature_mgr = FeatureManager(self._config['frontend'], self._camera_model)
        extrinsic = self._load_extrinsic_yaml()
        self._mount_ready = not extrinsic['placeholder']
        self._msckf = MSCKF(self._config['estimator'], self._camera_model, extrinsic)

    def _advance_to(self, stamp, timeout=.05):
        ns = stamp.sec * 10**9 + stamp.nanosec
        previous = self._timeline.cursor
        limit = self._max_coast_ns if self._initialized else ImuTimeline.FLOW_TIMEOUT_NS
        batch = self._timeline.take(ns, timeout, max_image_gap_ns=limit)
        if batch is None:
            self.get_logger().warn(f"Image outside IMU timeline: {dict(self._timeline.rejected)}",
                                   throttle_duration_sec=2.)
            return False
        restart, steps = batch
        if restart:
            self._restart_after_gap()
        elif previous is not None and ns - previous > ImuTimeline.FLOW_TIMEOUT_NS:
            # The timeline has continuous coverage, but KLT and the stationary
            # gate cannot use an old image. Keep the IMU marginal and origin.
            self._prev_img = self._prev_kps = None
            self._feature_mgr.clear_tracks()
            if self._spatial is not None:
                self._spatial.clear()
            self._msckf.state.clear_camera_window()
            self._visual_flow_valid = self._last_zupt_applied = False
            self._camera_recoveries += 1
            self.get_logger().warn(
                f"Camera gap {(ns-previous)/1e6:.1f}ms with IMU coverage. "
                f"Reseeding tracks, origin preserved. Recoveries={self._camera_recoveries}")
        if sum(step[2] for step in steps) > .2:
            self._visual_flow_valid = False
            if self._zupt.rest_bias is not None:
                self._zupt.rest_bias.reset()
        for step in steps:
            self._integrate_sample(*step)
        return True

    def _integrate_sample(self, gyro, accel, dt, physical_dt):
        if physical_dt:
            self._zupt.add_measurement(gyro, accel)
        if not self._initialized:
            if not physical_dt:
                return
            self._initializer.add_imu_measurement(gyro, accel, physical_dt)
            return

        rest = self._zupt.rest_bias
        stopped = rest is not None and rest.sample(gyro, dt, physical_dt, self._msckf.state.b_g)
        if self._velocity_observer is not None:
            observer = self._velocity_observer
            # Both propagation paths must see the same zero angular rate.
            observer.integrate(observer.bias if stopped else gyro, accel, dt)

        # IMU propagation – short locked section
        with self._lock:
            self._msckf.propagate(gyro, accel, dt, stopped=stopped)

            # A split integration step supplies no new stationary evidence.
            if not physical_dt:
                return
            flow = self._last_visual_flow_px if self._visual_flow_valid else None
            self._last_zupt_applied = self._zupt.allow_update(physical_dt, flow)
            if self._last_zupt_applied:
                self._msckf.update_zero_velocity(self._zupt.zupt_noise)

            if self._planar.enabled:
                for H_p, r_p, R_p in self._planar.get_pseudo_measurements(
                        self._msckf.state.state_dim, self._msckf.state.R_GI):
                    r_p[0] = -self._msckf.state.v_GI[2]
                    self._msckf._kalman_update(H_p, r_p, R_p)

            # ── Position sanity clamp ─────────────────────────────────────────
            # If the filter has blown up (common symptom: position jumps to
            # hundreds of meters while stationary), log loudly and reset
            # velocity to zero. We do NOT reset position — a large position
            # offset is still useful for debugging; zeroing it silently would
            # hide the problem. The right fix is always to address the root
            # cause (bad noise params, bad dt, bad gravity alignment), not to
            # quietly clamp.
            pos_norm = float(np.linalg.norm(self._msckf.state.p_GI))
            vel_norm = float(np.linalg.norm(self._msckf.state.v_GI))
            if pos_norm > 200.0 or vel_norm > 20.0:
                self.get_logger().warn(
                    f"⚠️  RUNAWAY STATE DETECTED: |p|={pos_norm:.1f}m |v|={vel_norm:.1f}m/s. "
                    f"Clamping velocity to zero. Check accel_bias_walk, gravity alignment, "
                    f"and IMU dt. This is NOT a TF/coordinate-frame bug.",
                    throttle_duration_sec=2.0)
                self._msckf.state.v_GI = np.zeros(3)

    def _image_callback(self, msg: Image):
        if not self._camera_ready:
            return
        model = self._camera_model
        if ((msg.width, msg.height) != (model.width, model.height)
                or msg.encoding != 'bgr8' or msg.step != 3 * msg.width
                or len(msg.data) != msg.height * msg.step):
            self.get_logger().warn(
                f"Skipping {msg.width}×{msg.height} {msg.encoding}. "
                f"Expected calibrated {model.width}×{model.height} packed BGR8.",
                throttle_duration_sec=2.)
            return
        if self._pacer is not None and not self._pacer.accept(msg.header.stamp):
            return
        self._img_queue.put(msg)

    def _image_worker(self):
        while True:
            msg = self._img_queue.get()
            try:
                stamp = camera_stamp(msg.header.stamp, self._camera_offset_ns)
                if not self._advance_to(stamp):
                    continue
                h, w = msg.height, msg.width
                bgr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                gray_undist = self._camera_model.undistort_image(gray)
                self._process_frame(stamp, gray_undist)
            except Exception as e:
                import traceback
                self.get_logger().error(
                    f"Frame error: {e}\n{traceback.format_exc()}",
                    throttle_duration_sec=2.0)

    # ── Core frame processing ────────────────────────────────────────────────
    def _process_frame(self, stamp, gray: np.ndarray):
        t0 = time.time()

        if not self._initialized:
            self._process_frame_init(stamp, gray)
            return

        self._frame_id += 1

        # ─ 1. Compute visual data (no lock) ──────────────────────────────
        pts_curr, valid = self._track_features(gray)
        if self._velocity_observer is not None:
            self._observe_velocity(stamp, gray, pts_curr, valid)
        new_pts, new_descs = self._extract_new_features(gray, valid)

        # ─ 2. MSCKF update (locked) ─────────────────────────────────────
        with self._lock:
            marginalized, _ = self._feature_mgr.process_frame(
                gray, pts_curr, valid, new_pts, new_descs,
                window_size=self._msckf.state.max_window)

            if marginalized:
                self._msckf.update_with_features(marginalized)

            self._msckf.augment_state(self._frame_id)

            # Copy camera window for thread‑safe triangulation
            if self._motion is not None:
                ns = stamp.sec*10**9 + stamp.nanosec
                self._motion.update(ns, self._msckf.state, self._visual_sample, gray)
                cam_window = self._motion.cameras(self._msckf.state) if marginalized else []
            else:
                cam_window = list(self._msckf.state.camera_window)

        # When a whole cohort retires together, retain only enough endpoints
        # for one velocity-only KLT pass. Never extend an MSCKF track.
        if self._velocity_observer is not None and not self._feature_mgr.n_active:
            endpoints = pts_curr[valid]
            if len(endpoints) >= 10:
                self._retired_pts = endpoints[::(len(endpoints)+47)//48].copy()

        # ─ 3. Refine existing display geometry before admitting this batch.
        if self._refiner is not None and self._refiner.pending:
            with self._map_lock:
                self._refiner.update(self._map_points, self._motion, self._visual_sample,
                                     self._map_scale_trace)
        if marginalized:
            if self._map_limits and self._img_queue.busy():
                self._map_busy += 1
            elif self._map_limits and not self._map_limits.has_baseline(cam_window, self._camera_model):
                self._map_static += 1
            else:
                self._triangulate_and_store(marginalized, cam_window)

        if self._reference_mapping:
            batch = self._reference_tracks.update(
                self._frame_id, self._motion,
                moving=not self._last_zupt_applied and not self._img_queue.busy())
            if batch:
                self._triangulate_and_store(*batch, emitted=self._reference_tracks.emitted)

        if self._spatial is not None and self._motion is not None:
            batch = self._spatial.update(
                self._frame_id, gray, self._feature_mgr.current_pts, self._camera_model,
                moving=self._motion.active and not self._last_zupt_applied and self._last_visual_flow_px > .3,
                busy=self._img_queue.busy(),
                previous=self._prev_img if self._spatial_ranking == 'contrast_motion' else None)
            if batch:
                views = cam_window if marginalized else self._motion.cameras(self._msckf.state)
                if self._map_limits.has_baseline(views, self._camera_model):
                    self._triangulate_and_store(batch, views)

        # ─ 4. Publish odometry ──────────────────────────────────────────
        rest = self._zupt.rest_bias
        if rest is not None:
            flow = self._last_visual_flow_px if self._visual_flow_valid else None
            renewed = rest.frame(stamp.sec*10**9 + stamp.nanosec, gray, pts_curr, valid,
                                 flow, self._klt, self._msckf, self._zupt.is_stationary())
            if renewed:
                if self._velocity_observer is not None:
                    self._velocity_observer.bias = self._msckf.state.b_g.copy()
                self.get_logger().info(f"Stationary gyro bias renewed (count={rest.renewals})")
        if self._local is not None and self._motion is not None:
            self._local.update(self._motion.rotation, self._motion.position,
                               rest.fixed_view and self._zupt.is_stationary()
                               and self._visual_flow_valid)
        self._publish_odometry(stamp)
        self._prev_img = gray.copy()
        self._frame_times.append(time.time() - t0)

    def _observe_velocity(self, stamp, gray, pts, valid):
        # Keep the old track indices until FeatureManager consumes this frame.
        ns = stamp.sec*10**9 + stamp.nanosec
        previous = current = np.empty((0, 2))
        retired, self._retired_pts = self._retired_pts, None
        source = self._feature_mgr.current_pts
        if (not len(valid) and retired is not None and self._prev_img is not None
                and 0 < ns-self._velocity_observer.last_ns <= VisualVelocity.PAIR_NS):
            source = retired
            pts, valid = self._klt.track(self._prev_img, gray, source)
        if valid.any():
            c = self._camera_model
            center, focal = (c.cx, c.cy), (c.fx, c.fy)
            previous = (source[valid] - center) / focal
            current = (pts[valid] - center) / focal
        sample = self._velocity_observer.observe(ns, previous, current)
        self._visual_sample = sample
        if sample is not None:
            msg = Vector3Stamped()
            msg.header.stamp = stamp
            msg.header.frame_id = 'base_link'
            msg.vector.x, msg.vector.y, msg.vector.z = map(float, sample.body_mps)
            self._velocity_pub.publish(msg)

    def _track_features(self, gray):
        """KLT tracking – returns (pts_curr, valid) or empty arrays.
        Also records mean optical-flow magnitude of matched points, used
        as the visual-motion gate for ZUPT (see _process_frame)."""
        if self._prev_img is not None and self._feature_mgr.n_active > 0:
            prev_pts = self._feature_mgr.current_pts
            if self._spatial is not None and self._spatial.n_active:
                pts_curr, valid, extra, ok = self._klt.track_split(
                    self._prev_img, gray, prev_pts, self._spatial.points)
                self._spatial.advance(self._frame_id, extra, ok, gray.shape, self._camera_model)
            else:
                pts_curr, valid = self._klt.track(self._prev_img, gray, prev_pts)
            n_valid = int(np.count_nonzero(valid))
            if n_valid > 0:
                flow = np.linalg.norm(pts_curr[valid] - prev_pts[valid], axis=1)
                self._last_visual_flow_px = float(np.mean(flow))
            else:
                self._last_visual_flow_px = 0.0
            # Only trust this as a "no motion" signal if we actually have
            # enough tracked features to be confident — in a feature-poor
            # scene (low texture, dark) we'd rather skip a ZUPT update than
            # risk falsely zeroing velocity during real motion.
            self._visual_flow_valid = n_valid >= self._zupt_min_features
            return pts_curr, valid
        self._last_visual_flow_px = 0.0
        self._visual_flow_valid = False
        return np.zeros((0, 2), dtype=np.float32), np.zeros(0, dtype=bool)

    def _extract_new_features(self, gray, valid):
        """ORB extraction – returns (new_pts, new_descs) or empty arrays."""
        if self._feature_mgr.needs_new_features or self._prev_img is None:
            excl_mask = self._orb.create_exclusion_mask(
                gray.shape,
                self._feature_mgr.current_pts[valid] if valid.any() else None)
            return self._orb.detect_and_describe(gray, excl_mask)
        return np.zeros((0, 2), dtype=np.float32), np.zeros((0, 32), dtype=np.uint8)

    # ── Initialisation logic ────────────────────────────────────────────────
    def _process_frame_init(self, stamp, gray: np.ndarray):
        init = self._initializer
        if not init.ready:
            return
        # Check recent motion after the inertial window. A phone can change
        # exposure, focus or stabilization while the IMU remains stationary.
        now_ns = stamp.sec * 10**9 + stamp.nanosec
        if self._anchor_generation != init.generation:
            self._prev_kps, _ = self._orb.detect_and_describe(gray)
            self._prev_img = gray.copy()
            self._anchor_generation = init.generation
            self._anchor_ns = now_ns
            return
        if now_ns - self._anchor_ns < 500_000_000:
            return
        stationary = False
        if self._prev_kps is not None and len(self._prev_kps) >= self._zupt_min_features:
            pts, valid = self._klt.track(self._prev_img, gray, self._prev_kps)
            if np.count_nonzero(valid) >= self._zupt_min_features:
                shifts = np.linalg.norm(pts[valid] - self._prev_kps[valid], axis=1)
                stationary = np.median(shifts) < self._zupt_visual_flow_thresh
        self._anchor_generation = None
        self._prev_img = self._prev_kps = None
        if not stationary:
            self.get_logger().warn("Startup needs a still, textured view. Rechecking camera.",
                                   throttle_duration_sec=3.)
            return
        init.confirm_stationary(True)
        initial = init.get_initial_state()
        with self._lock:
            self._msckf.initialize_from(initial)
        if self._velocity_pub is not None and self._mount_ready:
            self._velocity_observer = VisualVelocity(
                self._msckf.R_IC, self._msckf.p_IC, self._msckf.state.b_g,
                block_s=self._velocity_block_s, calibration=self._velocity_calibration,
                startup_s=self._startup_s, scale_ramp=self._scale_ramp)
            if self._metric_motion:
                anchor = (AttitudeAnchor(self._camera_model.K, self._msckf.R_IC)
                          if self._anchor_enabled else None)
                self._motion = MetricMotion(self._msckf.state, self._velocity_observer,
                                            self._map_limits, now_ns, attitude_anchor=anchor,
                                            position_anchor=self._position_anchor,
                                            align_heading=self._align_heading,
                                            view_recovery=self._view_recovery)
                if self._reference_mapping:
                    self._reference_tracks = ReferenceTracks(self._map_limits)
        self._initialized = True
        self.get_logger().info(
            f"Static VIO initialized after {initial['gyro_average_s']:.3f}s. "
            "Yaw is relative. Monocular motion scale is unobserved.")

    # ── Triangulation ───────────────────────────────────────────────────────
    def _triangulate_and_store(self, marginalized_features: list, cam_window: list, *, emitted=None):
        """Triangulate new map points. Uses a pre-built camera dictionary for speed."""
        candidates = 0
        reject_no_obs   = 0
        reject_dlt_fail = 0
        reject_behind   = 0
        reject_parallax = 0
        reject_reproj   = 0
        reject_depth    = 0
        accepted        = 0

        cam_dict = {cam.frame_id: (cam.R_GC, cam.p_GC) for cam in cam_window}
        new_pts = []
        spans = []
        trace_id = None

        reject_admission = 0
        limits = self._map_limits
        min_views = limits.min_views if limits else 3
        for feat in marginalized_features:
            candidates += 1
            if feat.n_observations < min_views:
                reject_no_obs += 1
                continue

            poses = []       # list of (R_GC, p_GC)
            obs_norm = []    # list of (u, v)
            for frame_id, uv_norm in feat.observations:
                cam = cam_dict.get(frame_id)
                if cam is not None:
                    poses.append(cam)
                    obs_norm.append(np.asarray(uv_norm, dtype=np.float64))

            if len(poses) < min_views:
                reject_no_obs += 1
                continue

            # Reject low-parallax tracks before building or solving a DLT system.
            bearing_0 = poses[0][0] @ np.array([obs_norm[0][0], obs_norm[0][1], 1.0])
            bearing_0 /= np.linalg.norm(bearing_0)
            bearing_n = poses[-1][0] @ np.array([obs_norm[-1][0], obs_norm[-1][1], 1.0])
            bearing_n /= np.linalg.norm(bearing_n)
            cos_ang = float(np.clip(bearing_0 @ bearing_n, -1.0, 1.0))
            parallax_deg = np.degrees(np.arccos(cos_ang))

            if parallax_deg < (limits.min_parallax_deg if limits else 2.0):
                reject_parallax += 1
                continue

            p3d = self._triangulate_dlt(poses, obs_norm, rank_check=limits is not None)
            if p3d is None:
                reject_dlt_fail += 1
                continue

            # Sanity checks (relaxed for indoor Pi‑5 usage)
            if not np.all(np.isfinite(p3d)):
                continue

            if limits is not None:
                span = limits.depth_span(p3d, poses, obs_norm, self._camera_model)
                if span is not None:
                    new_pts.append(p3d.astype(np.float32))
                    spans.append(span)
                    accepted += 1
                    if emitted is not None:
                        emitted.add(feat.id)
                    if self._map_trace is not None:
                        observed = [(i, xy) for i, xy in feat.observations if i in cam_dict]
                        trace_id = self._map_trace(p3d, poses, observed)
                else:
                    reject_admission += 1
                continue

            behind = False
            for (R_GC, p_GC) in poses:
                p_cam = R_GC.T @ (p3d - p_GC)
                if p_cam[2] < 0.05:
                    behind = True
                    break

            if behind:
                reject_behind += 1
                continue

            fx = self._camera_model.fx
            reproj_ok = True
            for (R_GC, p_GC), uv in zip(poses, obs_norm):
                p_cam = R_GC.T @ (p3d - p_GC)
                if p_cam[2] < 1e-6:
                    reproj_ok = False
                    break
                proj = p_cam[:2] / p_cam[2]
                if np.linalg.norm(proj - uv) * fx > 12.0:   # was 15.0
                    reproj_ok = False
                    break
            if not reproj_ok:
                reject_reproj += 1
                continue

            first_p_cam = poses[0][0].T @ (p3d - poses[0][1])
            depth = float(first_p_cam[2])
            
            if depth < 0.1 or depth > 30.0: # was 0.05 and 50.0
                reject_depth += 1
                continue
            
            new_pts.append(p3d.astype(np.float32))
            accepted += 1

        # Add to circular buffer.
        #
        # OLD BEHAVIOUR (bug): when the buffer was full, new points
        # overwrote starting from index 0, which on every subsequent
        # overflow effectively threw away almost the entire accumulated
        # map and replaced it with just the latest batch. That contradicts
        # the "persistent map" behaviour described in the project report.
        # NEW BEHAVIOUR: a real wraparound circular buffer — oldest points
        # are overwritten in order, newest points are always kept, and nothing
        # is bulk-discarded.
        if new_pts:
            with self._map_lock:
                new_arr = np.asarray(new_pts, dtype=np.float32)
                n_new = new_arr.shape[0]
                start = self._map_write_ptr
                if n_new >= self._MAX_MAP_PTS:
                    start = 0
                    self._map_points[:] = new_arr[-self._MAX_MAP_PTS:]
                    self._map_pts_count = self._MAX_MAP_PTS
                    self._map_write_ptr = 0
                else:
                    end = self._map_write_ptr + n_new
                    if end <= self._MAX_MAP_PTS:
                        self._map_points[self._map_write_ptr:end] = new_arr
                    else:
                        first = self._MAX_MAP_PTS - self._map_write_ptr
                        self._map_points[self._map_write_ptr:] = new_arr[:first]
                        self._map_points[:n_new - first] = new_arr[first:]
                    self._map_write_ptr = end % self._MAX_MAP_PTS
                    self._map_pts_count = min(self._MAX_MAP_PTS, self._map_pts_count + n_new)
                if self._refiner is not None:
                    # Reference matches use a different depth parameterization.
                    pivot = cam_window[-1].p_GC if emitted is None else None
                    spans = spans[-self._MAX_MAP_PTS:]
                    first = trace_id-len(spans)+1 if trace_id is not None else None
                    self._refiner.record(start, spans, pivot, self._motion, first)

            self.get_logger().info(
                f"Triangulation: {candidates} candidates → {accepted} accepted "
                f"(obs:{reject_no_obs} dlt:{reject_dlt_fail} behind:{reject_behind} "
                f"parallax:{reject_parallax} reproj:{reject_reproj} depth:{reject_depth} admission:{reject_admission})",
                throttle_duration_sec=2.0)

    _triangulate_dlt = staticmethod(solve_dlt)

    # ── Publishers ────────────────────────────────────────────────────────────
    def _publish_odometry(self, stamp):
        s = self._msckf.state
        # Odometry pose is in odom, twist in child_frame_id. The launch
        # defines base_link coincident with the IMU, so no arm term here.
        output = self._motion
        q = output.quaternion if output else s.q_GI
        p = output.position if output else s.p_GI
        v = output.rotation.T @ output.velocity if output else s.R_GI.T @ s.v_GI
        local = self._local if output else None
        if local is not None:
            if local.held:
                v = np.zeros(3)
            q, p = rot_to_quat(local.rotation), local.position

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(p[0])
        odom.pose.pose.position.y = float(p[1])
        odom.pose.pose.position.z = float(p[2])
        odom.pose.pose.orientation.w = float(q[0])
        odom.pose.pose.orientation.x = float(q[1])
        odom.pose.pose.orientation.y = float(q[2])
        odom.pose.pose.orientation.z = float(q[3])
        odom.twist.twist.linear.x = float(v[0])
        odom.twist.twist.linear.y = float(v[1])
        odom.twist.twist.linear.z = float(v[2])
        self._pub_odom.publish(odom)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = float(p[0])
        tf_msg.transform.translation.y = float(p[1])
        tf_msg.transform.translation.z = float(p[2])
        tf_msg.transform.rotation.w = float(q[0])
        tf_msg.transform.rotation.x = float(q[1])
        tf_msg.transform.rotation.y = float(q[2])
        tf_msg.transform.rotation.z = float(q[3])
        if local is None:
            self._tf_broadcaster.sendTransform(tf_msg)
        else:
            rotation, offset = local.map_from_odom
            correction = TransformStamped()
            correction.header.stamp = stamp
            correction.header.frame_id = 'map'
            correction.child_frame_id = 'odom'
            t, r = correction.transform.translation, correction.transform.rotation
            t.x, t.y, t.z = map(float, offset)
            r.w, r.x, r.y, r.z = map(float, rot_to_quat(rotation))
            self._tf_broadcaster.sendTransform([correction, tf_msg])
            if self._pub_map_odom.get_subscription_count():
                mapped = Odometry()
                mapped.header.stamp = stamp
                mapped.header.frame_id = 'map'
                mapped.child_frame_id = 'base_link'
                mapped.twist = odom.twist
                t, r = mapped.pose.pose.position, mapped.pose.pose.orientation
                t.x, t.y, t.z = map(float, output.position)
                r.w, r.x, r.y, r.z = map(float, output.quaternion)
                self._pub_map_odom.publish(mapped)

        ps = PoseStamped()
        ps.header = odom.header
        ps.pose = odom.pose.pose
        self._path.header.stamp = stamp
        self._path.poses.append(ps)
        if len(self._path.poses) > 500:
            self._path.poses = self._path.poses[-500:]
        # Preserve history but avoid serializing 500 poses without a listener.
        if self._pub_path.get_subscription_count():
            self._pub_path.publish(self._path)

    def _timer_publish_map_points(self):
        if not self._initialized:
            return
        with self._map_lock:
            count = self._map_pts_count
            if count == 0:
                return
            pts_arr = self._map_points[:count].copy()
            # Keep the existing /odom, path and dashboard cloud in one frame.
            if self._local is not None:
                rotation, offset = self._local.map_from_odom
                pts_arr = ((pts_arr - offset) @ rotation).astype(np.float32)

        N = pts_arr.shape[0]
        if not np.all(np.isfinite(pts_arr)):
            pts_arr = pts_arr[np.all(np.isfinite(pts_arr), axis=1)]
            N = pts_arr.shape[0]
            if N == 0:
                return

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud = PointCloud2()
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.header.frame_id = 'odom'
        cloud.height = 1
        cloud.width = N
        cloud.fields = fields
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * N
        cloud.is_dense = True
        cloud.data = pts_arr.tobytes()
        self._pub_pts.publish(cloud)

    def _print_stats(self):
        n_map = self._map_pts_count
        if not self._frame_times:
            status = "UNINITIALIZED" if not self._initialized else "RUNNING"
            self.get_logger().info(
                f"[{status}] IMU: {self._n_imu}  Frames: {self._frame_id}  MapPts: {n_map}")
            return

        avg_ms = 1000 * np.mean(tuple(self._frame_times))
        dropped, waits = self._img_queue.stats()
        overflow, expired, retained = self._img_queue.counts()
        wait_ms = 1000 * np.percentile(waits, 95) if waits else 0.
        n_feats = self._feature_mgr.n_active if self._feature_mgr else 0
        n_spatial = self._spatial.n_active if self._spatial is not None else 0
        p = self._msckf.state.p_GI if self._initialized else np.zeros(3)
        bias = np.degrees(self._msckf.state.b_g)

        motion = self._motion
        if motion is not None:
            p = motion.position.copy()
        imu_hz = (1.0 / np.mean(self._imu_dt_window)) if self._imu_dt_window else 0.0

        self.get_logger().info(
            f"  Frames: {self._frame_id} | Avg: {avg_ms:.1f}ms | "
            f"Paced out: {self._pacer.skipped if self._pacer else 0} | "
            f"Features: {n_feats + n_spatial} (map-only {n_spatial}) | MapPts: {n_map} | "
            f"Visual batches rejected: {self._msckf.rejected_batches}/{self._msckf.visual_batches} | "
            f"Limited: {self._msckf.limited_batches} | "
            f"Fused tracks: {self._msckf.fused_tracks} | "
            f"Metric flow: {motion is not None and motion.active} | "
            f"View recovery: {motion is not None and motion.recovered} | "
            f"Pos: [{p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}]m | "
            f"Gyro bias xyz (deg/s): [{bias[0]:.4f}, {bias[1]:.4f}, {bias[2]:.4f}] | "
            f"Sync lag: {self._timeline.lag_ns / 1e6:.1f}ms | Sync rejects: {dict(self._timeline.rejected)} | "
            f"Drop: {dropped} | Queue P95: {wait_ms:.2f}ms | "
            f"Overflow: {overflow} Expired: {expired} Late kept: {retained} | "
            f"Map skipped busy/baseline: {self._map_busy}/{self._map_static} | "
            f"IMU: {self._n_imu} ({imu_hz:.0f}Hz) | "
            f"ZUPT(state={self._zupt.state},"
            f"flow={self._last_visual_flow_px:.1f}px,"
            f"applied={'YES' if self._last_zupt_applied else 'no'})",
            throttle_duration_sec=5.0)


def main(args=None):
    cv_threads = int(os.environ.get("OPENVIO_CV_THREADS", "1"))
    if cv_threads < 1:
        raise ValueError("OPENVIO_CV_THREADS must be positive")
    cv2.setNumThreads(cv_threads)
    from openvio_slam.utils.local_transport import prepare_local_transport
    local = prepare_local_transport(camera=True)
    rclpy.init(args=args)
    node = OpenVIOSLAMNode()
    if local:
        node.get_logger().info('VIO transport profile: Fast DDS local shared memory and UDPv4')
    node.get_logger().info(
        f"OpenBLAS thread setting={os.environ.get('OPENBLAS_NUM_THREADS', 'auto')}, "
        f"OpenCV threads={cv2.getNumThreads()}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
