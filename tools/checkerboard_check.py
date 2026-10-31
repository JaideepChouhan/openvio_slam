#!/usr/bin/env python3
"""
checkerboard_check.py — verify checkerboard readability before calibration

Subscribes to /image (ROS 2), detects an 8x6 inner-corner checkerboard on
every frame, and reports whether the view is usable for camera calibration.

Distinguishes four kinds of failure that cameracalibrator silently drops:
  • board not detected at all           → out of frame, bad lighting, occluded
  • detected but corner spacing < 10px  → too far, subpixel refinement fails
  • detected but sharpness < threshold  → motion blur or focus
  • detected but too small / dark       → board fills too little of the frame

Live overlay shows detection state, corner distance (px), board area (%),
Laplacian sharpness, and the peak sharpness seen in the recent past — so
motion blur shows up as a sharp drop from peak.

Keys:
  q — quit and print session summary
  s — save current frame to ~/checkerboard_check/

Usage:
    python3 checkerboard_check.py
    python3 checkerboard_check.py --topic /image --pattern 8x6
"""

import argparse
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CheckerboardChecker(Node):

    def __init__(self, topic, pattern, save_dir,
                 min_dist_px=10.0, min_sharpness=100.0,
                 min_area_frac=0.05, blur_ratio=0.4):
        super().__init__('checkerboard_checker')
        self.pattern        = pattern          # (cols, rows) = inner corners
        self.save_dir       = save_dir
        self.min_dist_px    = min_dist_px
        self.min_sharpness  = min_sharpness
        self.min_area_frac  = min_area_frac
        self.blur_ratio     = blur_ratio
        os.makedirs(save_dir, exist_ok=True)

        self.frame_count    = 0
        self.saved_count    = 0
        self.detected_prev  = None
        self.history        = deque(maxlen=500)
        self.last_log_t     = 0.0
        self.sharpness_hist = deque(maxlen=30)

        self.sub = self.create_subscription(Image, topic, self._cb, 10)
        self.get_logger().info(
            f"Listening on {topic} for {pattern[0]}x{pattern[1]} inner corners. "
            f"Window 'Checkerboard Check': q=quit  s=save current frame")

    # ── Image conversion (no cv_bridge dependency) ───────────────────────
    def _msg_to_bgr(self, msg):
        if msg.encoding == 'bgr8':
            return np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width, 3).copy()
        if msg.encoding == 'rgb8':
            arr = np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width, 3)
            return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if msg.encoding in ('mono8', '8UC1'):
            arr = np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width)
            return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
        raise ValueError(f"Unsupported encoding: {msg.encoding}")

    # ── Main callback ────────────────────────────────────────────────────
    def _cb(self, msg):
        try:
            frame = self._msg_to_bgr(msg)
        except Exception as e:
            self.get_logger().warn(f"convert: {e}")
            return

        self.frame_count += 1
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape

        sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        brightness = float(gray.mean())
        self.sharpness_hist.append(sharpness)
        peak_sharpness = max(self.sharpness_hist) if self.sharpness_hist else sharpness

        found, corners = cv2.findChessboardCorners(
            gray, self.pattern,
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)

        display = frame.copy()
        status_color = (0, 0, 255)
        metrics = dict(sharpness=sharpness, brightness=brightness,
                       min_dist=0.0, area_frac=0.0)
        reason_str = ""

        if found:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)

            pts = corners.reshape(-1, 2)

            # Min pairwise distance — adjacent corners are always the closest
            n = len(pts)
            min_dist = float('inf')
            for i in range(n):
                for j in range(i + 1, n):
                    d = float(np.linalg.norm(pts[i] - pts[j]))
                    if d < min_dist:
                        min_dist = d
            if min_dist == float('inf'):
                min_dist = 0.0

            xs, ys = pts[:, 0], pts[:, 1]
            bb_w = float(xs.max() - xs.min())
            bb_h = float(ys.max() - ys.min())
            area_frac = (bb_w * bb_h) / (w * h)

            metrics['min_dist'] = min_dist
            metrics['area_frac'] = area_frac

            reasons = []
            if min_dist < self.min_dist_px:
                reasons.append(f"TOO FAR ({min_dist:.1f}px)")
            if sharpness < self.min_sharpness:
                reasons.append(f"BLURRY ({sharpness:.0f})")
            elif peak_sharpness > 0 and sharpness < self.blur_ratio * peak_sharpness:
                reasons.append(f"MOTION BLUR (vs peak {peak_sharpness:.0f})")
            if area_frac < self.min_area_frac:
                reasons.append(f"SMALL ({area_frac*100:.1f}%)")
            if brightness < 40:
                reasons.append("DARK")
            if brightness > 220:
                reasons.append("OVEREXP")

            if reasons:
                status = "DETECTED (unusable)"
                status_color = (0, 165, 255)     # orange
                reason_str = ", ".join(reasons)
            else:
                status = "GOOD"
                status_color = (0, 255, 0)       # green

            cv2.drawChessboardCorners(display, self.pattern, corners, True)
            x0, y0 = int(xs.min()), int(ys.min())
            x1, y1 = int(xs.max()), int(ys.max())
            cv2.rectangle(display, (x0, y0), (x1, y1), status_color, 2)
        else:
            status = "NO DETECTION"
            metrics['min_dist'] = 0.0
            metrics['area_frac'] = 0.0

        # Live overlay
        cv2.putText(display, status, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, status_color, 2)
        cv2.putText(display, f"sharp:{sharpness:.0f} (peak {peak_sharpness:.0f})  "
                             f"bright:{brightness:.0f}",
                    (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
        if found:
            cv2.putText(display,
                        f"corner-dist:{metrics['min_dist']:.1f}px  "
                        f"area:{metrics['area_frac']*100:.1f}%",
                        (10, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
            if reason_str:
                cv2.putText(display, reason_str, (10, 101),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
        cv2.putText(display,
                    f"frame {self.frame_count}  saved {self.saved_count}",
                    (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)

        cv2.imshow('Checkerboard Check', display)
        key = cv2.waitKey(1) & 0xFF

        # Logging: transitions + periodic status while detected
        now = time.time()
        if self.detected_prev != found:
            if found:
                self.get_logger().info(
                    f"[{self.frame_count}] DETECTED status={status} "
                    f"dist={metrics['min_dist']:.1f}px "
                    f"area={metrics['area_frac']*100:.1f}% "
                    f"sharp={sharpness:.0f} bright={brightness:.0f}"
                    + (f"  -> {reason_str}" if reason_str else ""))
            else:
                self.get_logger().info(
                    f"[{self.frame_count}] LOST sharp={sharpness:.0f} "
                    f"bright={brightness:.0f} (peak {peak_sharpness:.0f})")
            self.detected_prev = found
            self.last_log_t = now
        elif found and now - self.last_log_t > 3.0:
            self.get_logger().info(
                f"[{self.frame_count}] status={status} "
                f"dist={metrics['min_dist']:.1f}px "
                f"area={metrics['area_frac']*100:.1f}% "
                f"sharp={sharpness:.0f}"
                + (f"  -> {reason_str}" if reason_str else ""))
            self.last_log_t = now

        self.history.append((now, found, status, dict(metrics)))

        if key == ord('q'):
            self._print_summary()
            rclpy.shutdown()
        elif key == ord('s'):
            tag = 'good' if status == 'GOOD' else ('det' if found else 'miss')
            fn = os.path.join(self.save_dir, f"f{self.saved_count:03d}_{tag}.png")
            cv2.imwrite(fn, frame)
            self.saved_count += 1
            self.get_logger().info(f"saved {fn}")

    # ── End-of-session summary ──────────────────────────────────────────
    def _print_summary(self):
        if not self.history:
            return
        n = len(self.history)
        n_det  = sum(1 for _, d, _, _ in self.history if d)
        n_good = sum(1 for _, _, s, _ in self.history if s == 'GOOD')
        print()
        print("=" * 72)
        print(f"Summary over {n} frames")
        print(f"  detected:       {n_det} ({100*n_det/n:.1f}%)")
        print(f"  detected+good:  {n_good} ({100*n_good/n:.1f}%)")
        if n_det:
            dists = [m['min_dist'] for _, d, _, m in self.history if d and m['min_dist'] > 0]
            areas = [m['area_frac'] for _, d, _, m in self.history if d]
            shs   = [m['sharpness'] for _, d, _, m in self.history if d]
            if dists:
                print(f"  corner dist px:  min {min(dists):.1f}  "
                      f"med {np.median(dists):.1f}  max {max(dists):.1f}")
            if areas:
                print(f"  area %:          min {min(areas)*100:.1f}  "
                      f"med {np.median(areas)*100:.1f}  max {max(areas)*100:.1f}")
            if shs:
                print(f"  sharpness:       min {min(shs):.0f}  "
                      f"med {np.median(shs):.0f}  max {max(shs):.0f}")
        print("=" * 72)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic',      default='/image')
    ap.add_argument('--pattern',    default='8x6',
                    help='inner corners, COLxROW (matches --size in cameracalibrator)')
    ap.add_argument('--save-dir',   default=os.path.expanduser('~/checkerboard_check'))
    ap.add_argument('--min-dist',   type=float, default=10.0,
                    help='min corner spacing in px below which subpixel refinement fails')
    ap.add_argument('--min-sharp',  type=float, default=100.0,
                    help='absolute Laplacian-variance sharpness floor')
    ap.add_argument('--min-area',   type=float, default=0.05,
                    help='min board area as fraction of frame')
    ap.add_argument('--blur-ratio', type=float, default=0.4,
                    help='flag as motion blur when sharpness < ratio * recent peak')
    args, ros_args = ap.parse_known_args()

    cols, rows = (int(x) for x in args.pattern.lower().split('x'))
    rclpy.init(args=ros_args)
    node = CheckerboardChecker(
        topic=args.topic, pattern=(cols, rows), save_dir=args.save_dir,
        min_dist_px=args.min_dist, min_sharpness=args.min_sharp,
        min_area_frac=args.min_area, blur_ratio=args.blur_ratio)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._print_summary()
    finally:
        cv2.destroyAllWindows()
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
