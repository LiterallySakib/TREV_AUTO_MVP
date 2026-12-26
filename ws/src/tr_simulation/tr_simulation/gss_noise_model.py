"""Simulate a two-axis ground speed sensor mounted on the vehicle."""

import math
import random

from tr_simulation.sensor_mount import add, cross


class GSSNoiseModel:
    """Independent per-axis white noise and scale errors fixed across a run."""

    def __init__(self, white_std=0.32, scale_std=0.005, seed=-1):
        if any(not math.isfinite(s) or s < 0 for s in (white_std, scale_std)):
            raise ValueError('GSS standard deviations must be finite and nonnegative')
        if seed < -1:
            raise ValueError('GSS seed must be -1 or nonnegative')
        self.white_std = white_std
        self.scale_std = scale_std
        self.rng = random.Random(None if seed == -1 else seed)
        self.last_stamp = None

    def sample(self, stamp, mount, linear, angular):
        """Return planar speed and marginal twist covariance in the sensor frame."""
        if self.last_stamp is None or stamp < self.last_stamp:
            self.scale = [self.rng.gauss(1., self.scale_std) for _ in range(2)]
        self.last_stamp = stamp
        velocity = mount.body_to_sensor(add(linear, cross(angular, mount.position)))
        measured = []
        covariance = [0.] * 36
        for axis, speed in enumerate(velocity[:2]):
            measured.append(speed * self.scale[axis] + self.rng.gauss(0., self.white_std))
            covariance[7 * axis] = self.white_std ** 2 + (speed * self.scale_std) ** 2
        # Twist has no per-channel unavailable flag. Consumers should use x/y only.
        for index in (14, 21, 28, 35):
            covariance[index] = 1e6
        return measured, covariance
