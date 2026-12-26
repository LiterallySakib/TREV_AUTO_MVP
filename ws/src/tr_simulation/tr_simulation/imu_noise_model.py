"""FSDS v2.2.0 IMU covariance and per-run startup bias model."""

import math
import random


# ImuSimpleParams.hpp: white-noise densities and bias random-walk densities.
ACCEL_WHITE = 0.24 * 9.80665e-3
ACCEL_WALK = 36.0e-6 * 9.80665 / math.sqrt(800.0)
GYRO_WHITE = math.radians(0.30) / math.sqrt(3600.0)
GYRO_WALK = math.radians(4.6) / 3600.0 / math.sqrt(500.0)


def native_white_variance(reported_variance, white_density, walk_density):
    """Recover the FSDS white variance from its squared sum of sigmas."""
    reported_sigma = math.sqrt(reported_variance)
    discriminant = reported_variance - 4.0 * white_density * walk_density
    if discriminant < 0.0:
        # Unexpected covariance: retain the reported variance rather than
        # inventing a smaller white-noise variance.
        return reported_variance
    # FSDS's regular IMU sample interval is short, so the larger of the
    # quadratic roots is the white-noise sigma, not the bias-increment sigma.
    white_sigma = 0.5 * (reported_sigma + math.sqrt(discriminant))
    return white_sigma ** 2


def corrected_covariance(covariance, white_density, walk_density, elapsed_s, startup_std):
    """Report marginal per-fix uncertainty, including the correlated biases."""
    result = list(covariance)
    if any(not math.isfinite(result[i]) or result[i] <= 0.0 for i in (0, 4, 8)):
        # The simulator normally publishes positive diagonal covariances.
        # Preserve ROS's unknown/unavailable convention otherwise.
        return [-1.0] + [0.0] * 8 if result[0] == -1.0 else [0.0] * 9
    bias_variance = walk_density ** 2 * elapsed_s + startup_std ** 2
    for i in (0, 4, 8):
        result[i] = native_white_variance(result[i], white_density, walk_density) + bias_variance
    return result


class IMUNoiseModel:
    """Add a constant startup bias and account for native IMU uncertainty."""

    def __init__(self, accel_startup_std=0.05, gyro_startup_std=0.005,
                 native_bias_prior_s=0.0, seed=-1):
        for value in (accel_startup_std, gyro_startup_std, native_bias_prior_s):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError('IMU startup sigmas and prior time must be nonnegative')
        if seed < -1:
            raise ValueError('IMU seed must be -1 or nonnegative')
        self.accel_startup_std = accel_startup_std
        self.gyro_startup_std = gyro_startup_std
        self.native_bias_prior_s = native_bias_prior_s
        self.rng = random.Random(None if seed == -1 else seed)
        self.first_stamp_ns = None
        self.last_stamp_ns = None
        self.accel_bias = (0.0,) * 3
        self.gyro_bias = (0.0,) * 3

    def apply(self, msg):
        """Correct covariance and add one startup bias per simulation run."""
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.last_stamp_ns is None or stamp < self.last_stamp_ns:
            self.first_stamp_ns = stamp
            self.accel_bias = tuple(self.rng.gauss(0.0, self.accel_startup_std) for _ in range(3))
            self.gyro_bias = tuple(self.rng.gauss(0.0, self.gyro_startup_std) for _ in range(3))
        self.last_stamp_ns = stamp
        elapsed_s = self.native_bias_prior_s + (stamp - self.first_stamp_ns) * 1e-9

        for axis, accel_bias, gyro_bias in zip('xyz', self.accel_bias, self.gyro_bias):
            accel = msg.linear_acceleration
            gyro = msg.angular_velocity
            setattr(accel, axis, getattr(accel, axis) + accel_bias)
            setattr(gyro, axis, getattr(gyro, axis) + gyro_bias)

        msg.linear_acceleration_covariance = corrected_covariance(
            msg.linear_acceleration_covariance, ACCEL_WHITE, ACCEL_WALK,
            elapsed_s, self.accel_startup_std,
        )
        msg.angular_velocity_covariance = corrected_covariance(
            msg.angular_velocity_covariance, GYRO_WHITE, GYRO_WALK,
            elapsed_s, self.gyro_startup_std,
        )
