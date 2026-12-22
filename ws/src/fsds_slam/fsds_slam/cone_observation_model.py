"""Simulate the original polar measurements from track coordinates in metres."""
import math
from random import Random

from .cone_observation import ConeObservation
from .pose2d import Pose2D


class ConeObservationModel:
    def __init__(self, observation_radius, max_observation_distance_behind,
                 gaussian_noise_range_sigma, gaussian_noise_bearing_sigma, noise_seed=-1):
        self.radius = observation_radius
        self.behind = max_observation_distance_behind
        self.range_sigma = gaussian_noise_range_sigma
        self.bearing_sigma = gaussian_noise_bearing_sigma
        if not math.isfinite(self.radius) or self.radius <= 0:
            raise ValueError('observation_radius must be positive and finite')
        if not all(math.isfinite(v) and v >= 0 for v in (self.behind, self.range_sigma, self.bearing_sigma)):
            raise ValueError('Rear visibility and noise sigmas must be nonnegative and finite')
        self.random = Random(None if noise_seed < 0 else noise_seed)

    def observe(self, track, pose: Pose2D):
        # The bridge has already converted centimetres, origin and y direction.
        c, s = math.cos(pose.theta), math.sin(pose.theta)
        for x, y, color in track:
            dx, dy = x - pose.x, y - pose.y
            forward, left = c * dx + s * dy, -s * dx + c * dy
            distance = math.hypot(forward, left)
            if not (0 < distance < self.radius and forward >= -self.behind):
                continue
            distance += self.random.gauss(0, self.range_sigma)
            if distance <= 0:
                continue
            bearing = math.atan2(left, forward) + self.random.gauss(0, self.bearing_sigma)
            yield ConeObservation(distance * math.cos(bearing), distance * math.sin(bearing)), color
