"""Keep map realignment out of local motion during a confirmed stop."""

import numpy as np


class LocalOdometry:
    """Factor T_map_body = T_map_odom @ T_odom_body without a release jump.

    Keep both poses in the same IMU body convention. During a hold, move
    only the map transform. Retain it on release so that only new motion
    reaches odometry. All stored arrays are replaced, never edited in place.
    """

    def __init__(self):
        self.map_from_odom = np.eye(3), np.zeros(3)
        self.rotation = self.position = None
        self.held = False

    def update(self, rotation, position, stationary):
        self.held = self.position is not None and stationary
        if self.held:
            align = rotation @ self.rotation.T
            self.map_from_odom = align, position - align @ self.position
        else:
            align, offset = self.map_from_odom
            self.rotation = align.T @ rotation
            self.position = align.T @ (position - offset)
