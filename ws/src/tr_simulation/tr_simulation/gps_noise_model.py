"""Model independent measurement noise and slowly varying GPS position bias."""

import math
import random


class GPSNoiseModel:
    """Generate GPS position errors in local east, north and up coordinates."""

    def __init__(self, white_xy=0.6, bias_xy=0.8, white_z=1.2, bias_z=1.6,
                 correlation_time_s=30.0, seed=-1):
        self.white_std = (white_xy, white_xy, white_z)
        self.bias_std = (bias_xy, bias_xy, bias_z)
        if any(not math.isfinite(x) or x < 0.0
               for x in self.white_std + self.bias_std):
            raise ValueError('GPS noise standard deviations must be finite and nonnegative')
        if not math.isfinite(correlation_time_s) or correlation_time_s <= 0.0:
            raise ValueError('GPS bias correlation time must be finite and positive')

        self.correlation_time_s = correlation_time_s
        self.rng = random.Random(None if seed == -1 else seed)
        self.bias = None
        self.last_stamp_ns = None

    def sample(self, stamp_ns):
        """Draw one error per unique acquisition timestamp; reset on a time jump."""
        if stamp_ns == self.last_stamp_ns:
            return None

        if self.last_stamp_ns is None or stamp_ns < self.last_stamp_ns:
            # Start with a bias drawn from its stationary distribution.
            self.bias = [self.rng.gauss(0.0, sigma) for sigma in self.bias_std]
        else:
            dt = (stamp_ns - self.last_stamp_ns) * 1e-9
            rho = math.exp(-dt / self.correlation_time_s)
            innovation_scale = math.sqrt(-math.expm1(-2.0 * dt / self.correlation_time_s))
            self.bias = [
                rho * bias + self.rng.gauss(0.0, sigma * innovation_scale)
                for bias, sigma in zip(self.bias, self.bias_std)
            ]

        self.last_stamp_ns = stamp_ns
        return tuple(bias + self.rng.gauss(0.0, sigma)
                     for bias, sigma in zip(self.bias, self.white_std))

    def position_covariance(self, covariance):
        """Add the per-fix marginal error variance to the native ENU covariance."""
        result = list(covariance)
        for index, white, bias in zip((0, 4, 8), self.white_std, self.bias_std):
            native = result[index]
            if not math.isfinite(native) or native < 0.0:
                native = 0.0
            result[index] = native + white ** 2 + bias ** 2
        return result


def offset_position(latitude, longitude, altitude, east, north, up):
    """Apply small WGS84 local ENU offsets to a geodetic GPS fix."""
    lat_rad = math.radians(latitude)
    semi_major_axis = 6_378_137.0
    eccentricity_sq = 6.69437999014e-3
    scale = math.sqrt(1.0 - eccentricity_sq * math.sin(lat_rad) ** 2)
    north_radius = semi_major_axis * (1.0 - eccentricity_sq) / scale ** 3
    east_radius = semi_major_axis * math.cos(lat_rad) / scale

    # FSDS tracks are local, away from the poles. Do not mix metres and degrees.
    noisy_latitude = latitude + math.degrees(north / north_radius)
    noisy_longitude = longitude + math.degrees(east / east_radius)
    if not -180.0 <= noisy_longitude <= 180.0:
        noisy_longitude = (noisy_longitude + 180.0) % 360.0 - 180.0
    return noisy_latitude, noisy_longitude, altitude + up
