"""Align GPS displacements with the local filter frame without an attitude sensor."""

import math

import numpy as np

from fsds_state_estimation.velocity_ekf import rotation


class LocalGPS:
    def __init__(self):
        self.origin = None
        self.origin_fix = None
        self.alignment = None

    def project(self, latitude, longitude):
        """Project a small track onto an east/north plane in metres."""
        latitude, longitude = math.radians(latitude), math.radians(longitude)
        if self.origin is None:
            self.origin = (latitude, longitude)
        lat0, lon0 = self.origin
        eccentricity_sq = 6.69437999014e-3
        scale = math.sqrt(1 - eccentricity_sq * math.sin(lat0)**2)
        north = (latitude - lat0) * 6_378_137 * (1 - eccentricity_sq) / scale**3
        east = math.remainder(longitude - lon0, math.tau) * 6_378_137 * math.cos(lat0) / scale
        return np.array([east, north])

    def update(self, ekf, position, variance):
        local = ekf.state[:2]
        sigma = math.sqrt(max(variance))
        if self.origin_fix is None:
            self.origin_fix = position
            self.local_fix = local.copy()
            self.origin_sigma = sigma
            return True

        displacement = position - self.origin_fix
        if self.alignment is None:
            # Match integrated body motion to GPS motion. Comparing two
            # displacement vectors works in turns and when reversing.
            motion = local - self.local_fix
            distance = np.linalg.norm(motion)
            uncertainty = math.hypot(sigma, self.origin_sigma)
            if distance < max(5.0, 6 * uncertainty):
                return True
            if abs(np.linalg.norm(displacement) - distance) > 4 * uncertainty:
                # A bad first fix must not prevent all future alignment.
                self.origin_fix = None
                return False
            angle = math.atan2(motion[1], motion[0]) - math.atan2(
                displacement[1], displacement[0]
            )
            self.alignment = rotation(angle)
            # Do not fuse the same fix again as an independent observation.
            return True

        residual = self.local_fix + self.alignment @ displacement - local
        covariance = self.alignment @ np.diag(variance) @ self.alignment.T
        return ekf.correct(residual, np.eye(6)[:2], covariance)
