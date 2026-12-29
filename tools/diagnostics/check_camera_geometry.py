"""Compare phone JPEGs with ROS pixels and a near-frontoparallel checkerboard.

Read only. No images are written. Run with the same ROS environment as VIO.
"""
import argparse
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


def measure(image, board):
    found, corners = cv2.findChessboardCorners(
        cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), board)
    if not found:
        return None
    cols, rows = board
    grid = corners.reshape(rows, cols, 2)
    across = np.median(np.diff(grid, axis=1).reshape(-1, 2), axis=0)
    down = np.diff(grid, axis=0).reshape(-1, 2)
    # The two possible corner orderings differ by 180 degrees.
    angle = np.degrees(np.arctan2(across[1], across[0])) % 180
    return np.linalg.norm(across), np.median(np.linalg.norm(down, axis=1)), min(angle, 180-angle)


def check(jpeg, image, info):
    if ((image.width, image.height) != (info.width, info.height)
            or image.encoding != 'bgr8' or image.step != 3 * image.width):
        raise ValueError("Inconsistent image layout or CameraInfo")
    pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
    decoded = cv2.imdecode(np.frombuffer(jpeg.data, np.uint8), cv2.IMREAD_COLOR)
    if not np.array_equal(decoded, pixels):
        raise ValueError("Decoded JPEG differs from /image")
    return pixels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board', type=int, nargs=2, default=(8, 6), metavar=('COLS', 'ROWS'))
    parser.add_argument('--samples', type=int, default=16)
    parser.add_argument('--timeout', type=float, default=10.)
    args = parser.parse_args()
    if args.samples < 1 or min(args.board) < 3 or not args.timeout > 0:
        parser.error('Need positive sample count and timeout, and at least 3 corners per axis')
    cv2.setNumThreads(1)
    pending, measurements = {}, []
    matched = 0

    def receive(msg):
        nonlocal matched
        stamp = msg.header.stamp
        key = stamp.sec, stamp.nanosec
        group = pending.setdefault(key, {})
        group[type(msg)] = msg
        if len(pending) > 32:
            del pending[next(iter(pending))]
        if len(group) != 3:
            return
        pending.pop(key, None)
        image = check(group[CompressedImage], group[Image], group[CameraInfo])
        if not matched:
            print(f"Image and CameraInfo {image.shape[1]}×{image.shape[0]}")
        matched += 1
        result = measure(image, tuple(args.board))
        if result is not None:
            measurements.append(result)

    rclpy.init()
    node = rclpy.create_node('check_camera_geometry')
    try:
        for topic, kind in (('/camera/image_raw/compressed', CompressedImage),
                            ('/image', Image), ('/camera_info', CameraInfo)):
            node.create_subscription(kind, topic, receive, 10)
        deadline = time.monotonic() + args.timeout
        while matched < args.samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(f"Pixel matches {matched}/{args.samples}, full boards {len(measurements)}/{matched}")
    if measurements:
        x, y, tilt = np.median(measurements, axis=0)
        print(f"Column and row spacing {x:.3f}, {y:.3f} px, ratio {y/x:.4f}, "
              f"row tilt {tilt:.1f} degrees")
    if not measurements or matched < args.samples:
        raise SystemExit('Insufficient synchronized frames or no complete board')


if __name__ == '__main__':
    main()
