"""Offline-fitted calibration at the published /imu boundary, before interpolation."""
import numpy as np


class AccelCalibration:
    """A common gain preserves the isotropic noise model in calibrated units."""

    def __init__(self, profile):
        if not isinstance(profile, dict) or set(profile) != {'offset_mps2', 'gain'}:
            raise ValueError('Expected accel_calibration with offset_mps2 and gain')
        gain = profile['gain']
        offset = np.asarray(profile['offset_mps2'])
        if (type(gain) not in (float, int) or not np.isfinite(gain) or gain <= 0
                or offset.shape != (3,) or offset.dtype.kind not in 'iuf'
                or not np.isfinite(offset).all()):
            raise ValueError('Expected finite XYZ offset and positive scalar gain')
        self.offset = offset.astype(float)
        self.gain = float(gain)

    def apply_in_place(self, sample):
        sample -= self.offset
        sample *= self.gain
