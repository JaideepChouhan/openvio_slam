"""Measure VIO stages during benchmark_vio replay, with the live stack isolated.

Pass the same arguments as tools/benchmark_vio.py. Run from the checkout root.
Add --exclude-board CORNERS.npz to mask the checkerboard for ORB and KLT.
The full image is still available to other subsystems such as the view anchor.
Add --exclude-reference too to reject thumbnail matches over the same region.
Stage times are calling-thread CPU per method invocation. The five slowest
published frames also show elapsed time from IMU advance through publication.
Camera transport, JPEG decoding and other ROS nodes are excluded.
MetricMotion.update includes the nested attitude and position anchor stages.
Do not sum their times into the total a second time.
Use --pace-15fps on a 15 FPS bag to space image arrivals in wall time.
This preserves the bag order and timestamps and does not simulate queue loss.
Add --parallax-audit to inspect the widest ray pairs and repeat triangulation
at 1 and 0.5 degrees. These extra computations invalidate service timings.
"""
import argparse
from collections import defaultdict
from functools import wraps
import json
import os
from pathlib import Path
import sys
import time

# benchmark_vio initializes the replay ROS domain and native worker limits.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools import benchmark_vio
from openvio_slam.estimator.attitude_anchor import AttitudeAnchor
from openvio_slam.estimator.metric_motion import MetricMotion
from openvio_slam.estimator.msckf import MSCKF
from openvio_slam.map.reference_tracks import ReferenceTracks
from openvio_slam.map.spatial_tracks import SpatialTracks
from openvio_slam.map.scale_refinement import ScaleRefinement
from openvio_slam.map.triangulator import Triangulator
from openvio_slam.frontend.feature_manager import FeatureManager
from openvio_slam.frontend.undistortion import PinholeCameraModel
from openvio_slam.utils.quaternion import rot_to_quat
import numpy as np


def ray_pairs(rotations, centers, observations):
    """Angle, baseline and exact-ray upper bound on the nearer range.

    For ranges a,b and angular separation t, the squared baseline equals
    (a-b)^2 + 4ab sin²(t/2). Pixel errors can violate this ideal geometry.
    This is a diagnostic only, never an estimator gate.
    """
    rays = np.ones((*observations.shape[:2], 3))
    rays[..., :2] = observations
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    world = (rotations.swapaxes(1, 2) @ rays[..., None])[..., 0]
    dots = world @ world.swapaxes(1, 2)
    i, j = np.unravel_index(dots.reshape(len(dots), -1).argmin(1), dots.shape[1:])
    angles = np.arccos(np.clip(dots[np.arange(len(dots)), i, j], -1., 1.))
    baseline = np.linalg.norm(centers[i]-centers[j], axis=1)
    bound = np.divide(baseline, 2*np.sin(.5*angles), out=np.full_like(angles, np.inf),
                      where=angles > 0)
    return np.degrees(angles), baseline, bound


class Indoor15Events(list):
    """Space input images before the service timer, preserving all IMU events."""

    def __iter__(self):
        deadline = None
        for event in super().__iter__():
            if event[1] == '/image':
                now = time.perf_counter()
                if deadline is not None and deadline > now:
                    time.sleep(deadline - now)
                # Rebase after an overrun rather than injecting a catch-up burst.
                deadline = max(now, deadline or now) + 1/15
            yield event


def main():
    if os.environ.get("ROS_DOMAIN_ID") == "0":
        raise SystemExit("Use an unused replay domain")
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--pace-15fps', action='store_true')
    parser.add_argument('--trace-local', type=Path,
                        help='Save local odometry and map alignment at published frames (NPZ)')
    parser.add_argument('--exclude-board', type=Path)
    parser.add_argument('--exclude-reference', action='store_true')
    extra, remaining = parser.parse_known_args()
    if extra.exclude_reference and not extra.exclude_board:
        parser.error('--exclude-reference needs --exclude-board')
    sys.argv[1:] = remaining
    if extra.pace_15fps:
        original_replay = benchmark_vio.replay

        def paced_replay(node, events, *args, **kwargs):
            return original_replay(node, Indoor15Events(events), *args, **kwargs)

        benchmark_vio.replay = paced_replay
    if extra.exclude_board:
        from tools.benchmarking.natural_replay import allowed, background_mask, exclude_target
        with np.load(extra.exclude_board, allow_pickle=False) as cache:
            mask = background_mask(cache)
        if extra.exclude_reference:
            original_fit = AttitudeAnchor._rotation

            def background_fit(anchor, p, q):
                # The reference uses pyrDown. Reject both endpoints before
                # fitting, and keep the same subset for translation and mapping.
                keep = allowed(mask, 2*p) & allowed(mask, 2*q)
                anchor.match_ids = anchor.match_ids[keep]
                anchor.pair = p[keep], q[keep]
                return original_fit(anchor, *anchor.pair)

            AttitudeAnchor._rotation = background_fit
        replay = benchmark_vio.replay

        def masked_replay(node, events, *args, **kwargs):
            exclude_target(node, mask)
            return replay(node, events, *args, **kwargs)

        benchmark_vio.replay = masked_replay
        print('Fraction excluded from ORB and KLT', float(np.mean(mask == 0)))
    calls = defaultdict(list)
    points = {}
    occupancy = []
    fields = ('visible', 'parallax', 'finite', 'positive_depth', 'in_front', 'reprojection')
    tracks = dict.fromkeys((*fields, 'tested', 'accepted'), 0)
    trials = {}
    pairs = []
    if '--parallax-audit' in sys.argv:
        sys.argv.remove('--parallax-audit')
        trials = {angle: dict.fromkeys(fields, 0) for angle in (1., .5)}
    support = dict(fit=0, recovered=0, fallback=0, max_pending_m=0.)
    triangulate = Triangulator.triangulate_tracks

    def audited(rotations, centers, observations, *args, **kwargs):
        result = triangulate(rotations, centers, observations, *args, **kwargs, audit=tracks)
        if trials and len(observations):
            pairs.append(np.column_stack(ray_pairs(rotations, centers, observations)))
        for angle, stats in trials.items():
            triangulate(rotations, centers, observations, min_parallax_deg=angle, audit=stats)
        return result

    Triangulator.triangulate_tracks = staticmethod(audited)
    node = benchmark_vio.OpenVIOSLAMNode
    slowest = []
    service_ms = []
    local_trace = []
    local_stamps = []
    trace_path = extra.trace_local
    frame = {}

    def instrument(owner, method, label=None):
        name = label or method
        original = getattr(owner, method)

        @wraps(original)
        def timed(self, *args, **kwargs):
            if method == '_advance_to':
                frame.clear()
                frame.update(start=time.perf_counter_ns(), cpu=time.thread_time_ns(),
                             stages=defaultdict(float))
            before = time.thread_time_ns()
            result = original(self, *args, **kwargs)
            end = time.thread_time_ns()
            elapsed = end - before
            calls[name].append(elapsed)
            if method == '_gate_track':
                tracks['tested'] += 1
                tracks['accepted'] += int(result is not None)
            if owner is MetricMotion and method == 'update':
                source = 'fit' if self.active else 'recovered' if self.recovered else 'fallback'
                support[source] += 1
                support['max_pending_m'] = max(support['max_pending_m'],
                                               float(np.linalg.norm(self._reference-self.position)))
            if frame:
                frame['stages'][name] += elapsed / 1e6
                if method == '_publish_odometry':
                    stamp = args[0]
                    service_ms.append((time.perf_counter_ns()-frame['start'])/1e6)
                    if trace_path is not None:
                        local = self._local
                        if local is None or self._motion is None:
                            raise ValueError('--trace-local requires metric motion and confirm_stops')
                        local_stamps.append(stamp.sec*10**9 + stamp.nanosec - self._camera_offset_ns)
                        local_trace.append((local.position, rot_to_quat(local.rotation),
                                            self._motion.heading, local.held))
                    extra = self._spatial.n_active if self._spatial is not None else 0
                    occupancy.append((self._feature_mgr.n_active + extra, extra))
                    slowest.append(dict(stamp_ns=stamp.sec*10**9 + stamp.nanosec,
                                        wall_ms=service_ms[-1],
                                        thread_ms=(end-frame['cpu'])/1e6,
                                        stage_cpu_ms=frame['stages']))
                    slowest.sort(key=lambda row: row['wall_ms'], reverse=True)
                    del slowest[5:]
                    frame.clear()
            if method == '_triangulate_and_store':
                if 'emitted' in kwargs:
                    points['reference_candidates'] = points.get('reference_candidates', 0) + len(args[0])
                    points['reference_emitted'] = len(kwargs['emitted'])
                points['retained'] = self._map_pts_count
                points['capacity'] = self._MAX_MAP_PTS
                points['candidates'] = points.get('candidates', 0) + len(args[0])
                points['peak'] = max(points.get('peak', 0), self._map_pts_count)
            return result
        setattr(owner, method, timed)

    for owner, methods in [
        (node, ('_advance_to', '_track_features', '_observe_velocity',
                '_extract_new_features', '_triangulate_and_store', '_publish_odometry')),
        (PinholeCameraModel, ('undistort_image',)),
        (FeatureManager, ('process_frame',)),
        (MSCKF, ('update_with_features', 'augment_state', '_gate_track')),
        (MetricMotion, ('update', 'cameras')),
    ]:
        for method in methods:
            instrument(owner, method)
    instrument(AttitudeAnchor, 'update', 'attitude_anchor')
    instrument(MetricMotion, '_align_camera', 'position_anchor')
    instrument(SpatialTracks, 'update', 'spatial_tracks')
    instrument(ReferenceTracks, 'update', 'reference_tracks')
    instrument(ScaleRefinement, 'update', 'revise_depths')
    instrument(ScaleRefinement, 'record', 'retain_depths')
    benchmark_vio.main()
    if trace_path is not None:
        if not local_trace:
            raise ValueError('No local odometry published')
        positions, quaternions, yaw, held = zip(*local_trace)
        with trace_path.open('xb') as stream:
            np.savez(stream, image_ns=local_stamps, position=positions,
                     quaternion=quaternions, heading_rad=yaw, held=held)
    if pairs:
        angles, baseline, bound = np.concatenate(pairs).T
        selected = angles >= 2.
        tracks['angle_deg_p50_p90_p99'] = np.percentile(angles, [50, 90, 99]).tolist()
        if selected.any():
            tracks['median_baseline_mm_at_2deg'] = float(np.median(baseline[selected])*1000)
            tracks['exact_range_below_10cm_at_2deg'] = int((bound[selected] < .1).sum())
    service = {}
    if service_ms:
        total, spatial = np.asarray(occupancy).T
        points.update(combined_active_peak=int(total.max()), spatial_peak=int(spatial.max()),
                      spatial_mean=float(spatial.mean()))
        service = dict(n=len(service_ms), paced_15fps=extra.pace_15fps,
                       p95_ms=np.percentile(service_ms, 95),
                       p99_ms=np.percentile(service_ms, 99), max_ms=max(service_ms),
                       over_15fps_budget=sum(ms > 1000/15 for ms in service_ms))
    print(json.dumps(dict(points=points, tracks=tracks, support=support, parallax_trials=trials,
                          service=service, slowest_frames=slowest, stages={
        k: dict(n=len(v), thread_cpu_s=sum(v)/1e9, mean_ms=np.mean(v)/1e6,
                p95_ms=np.percentile(v, 95)/1e6, p99_ms=np.percentile(v, 99)/1e6)
        for k, v in calls.items()})))


if __name__ == '__main__':
    main()
