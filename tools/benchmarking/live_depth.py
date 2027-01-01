"""Short-run instrumentation for the Indoor15 node. No estimator parameter changes.

Use in place of the normal estimator process. Stop with Ctrl+C to flush the
trace. Retains numeric observation history for the duration of the experiment.
"""
import argparse
from pathlib import Path
import runpy
import sys
import time
from unittest.mock import patch

import numpy as np


class DepthTrace:
    def __init__(self):
        self.frames = {}
        self.images = []
        self.timing = []
        self.active = []
        self.tracks = []
        self.spatial = []
        self.counts = []
        self.starts = []
        self.samples = []
        self.initial = []
        self.origin = []
        self.admit = []
        self.ray_ns = []
        self.rays = []

    def attach(self, node):
        def record(point, poses, observations):
            rotation, center = poses[0]
            z = float((rotation.T @ (point-center))[2])
            model = node._camera_model
            first, (x, y) = observations[0]
            self.samples.append([model.cx+x*model.fx, model.cy+y*model.fy, z, len(poses)])
            self.initial.append(z)
            self.origin.append(self.frames[first])
            self.admit.append(self.frames[node._frame_id])
            for fid, uv in observations:
                self.ray_ns.append(self.frames[fid])
                self.rays.append(tuple(uv))
            return len(self.initial)-1

        def revise(indices, ratios):
            for i, ratio in zip(indices, ratios):
                self.samples[i][2] *= ratio

        node._map_trace = record
        node._map_scale_trace = revise

    def process(self, frame, node, stamp, gray):
        if not node._initialized:
            return frame(node, stamp, gray)
        if node._frame_id == 0:
            self.frames.clear()
            self.starts.append(len(self.images))
        ns = stamp.sec*10**9 + stamp.nanosec - node._camera_offset_ns
        self.frames[node._frame_id+1] = ns
        start = time.perf_counter_ns()
        frame(node, stamp, gray)
        self.timing.append((time.perf_counter_ns()-start)*1e-6)
        self.images.append(ns)
        self.active.append(node._motion is not None and node._motion.active)
        self.tracks.append(node._feature_mgr.n_active)
        self.spatial.append(node._spatial.n_active if node._spatial is not None else 0)
        self.counts.append(node._map_pts_count)

    def save(self, stream):
        np.savez(stream, image_ns=np.asarray(self.images, np.int64), frame_ms=self.timing,
                 metric_active=self.active, map_retained=self.counts, active_tracks=self.tracks,
                 spatial_tracks=self.spatial,
                 map_image_ns=np.asarray(self.origin, np.int64), map_initial_depth=self.initial,
                 map_admit_ns=np.asarray(self.admit, np.int64), starts=self.starts,
                 map_uv_depth_views=np.asarray(self.samples).reshape(-1, 4),
                 map_ray_ns=np.asarray(self.ray_ns, np.int64),
                 map_rays=np.asarray(self.rays).reshape(-1, 2))


def main():
    from ament_index_python.packages import get_package_prefix
    from rclpy.executors import ExternalShutdownException
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('output', type=Path)
    args, remaining = parser.parse_known_args()
    path = Path(get_package_prefix('openvio_slam'))/'lib/openvio_slam/openvio_slam_node'
    module = runpy.run_path(str(path))
    cls = module['OpenVIOSLAMNode']
    init, frame = cls.__init__, cls._process_frame
    trace = DepthTrace()

    def start(node):
        init(node)
        trace.attach(node)

    def process(node, stamp, gray):
        return trace.process(frame, node, stamp, gray)

    with (args.output.open('xb') as stream, patch.object(sys, 'argv', [str(path), *remaining]),
          patch.object(cls, '__init__', start), patch.object(cls, '_process_frame', process)):
        try:
            module['main']()
        except ExternalShutdownException:
            pass
        finally:
            trace.save(stream)


if __name__ == '__main__':
    main()
