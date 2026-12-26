"""Verify the FSDS covariance and startup bias model without ROS."""

import math
import statistics
from types import SimpleNamespace
import unittest

from tr_simulation.imu_noise_model import ACCEL_WALK, ACCEL_WHITE, GYRO_WALK, GYRO_WHITE
from tr_simulation.imu_noise_model import corrected_covariance, IMUNoiseModel


def diagonal(value):
    """Construct a diagonal 3x3 covariance as a flat ROS array."""
    return [value, 0., 0., 0., value, 0., 0., 0., value]


def sample(sec=0, dt=0.01):
    """Produce a synthetic IMU sample with the exact native covariance formula."""
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)),
        linear_acceleration=SimpleNamespace(x=0., y=0., z=9.80665),
        angular_velocity=SimpleNamespace(x=0., y=0., z=0.),
        linear_acceleration_covariance=diagonal(
            (ACCEL_WHITE / math.sqrt(dt) + ACCEL_WALK * math.sqrt(dt)) ** 2),
        angular_velocity_covariance=diagonal(
            (GYRO_WHITE / math.sqrt(dt) + GYRO_WALK * math.sqrt(dt)) ** 2),
    )


class TestIMUNoiseModel(unittest.TestCase):
    """Check covariance, configuration and temporal behavior."""

    def test_native_covariance(self):
        """Recover white variance for several possible native sample intervals."""
        for white, walk in ((ACCEL_WHITE, ACCEL_WALK), (GYRO_WHITE, GYRO_WALK)):
            for dt in (0.001, 0.01, 0.02, 0.1):
                raw = diagonal((white / math.sqrt(dt) + walk * math.sqrt(dt)) ** 2)
                corrected = corrected_covariance(raw, white, walk, 120., 0.05)
                expected = white ** 2 / dt + walk ** 2 * 120. + 0.05 ** 2
                for index, value in enumerate(corrected):
                    self.assertAlmostEqual(value, expected if index in (0, 4, 8) else 0.)

    def test_startup_bias_and_elapsed_time(self):
        """Bias stays fixed across samples and marginal covariance grows with time."""
        model = IMUNoiseModel(native_bias_prior_s=20., seed=4)
        first, duplicate, later = sample(100), sample(100), sample(200)
        for msg in (first, duplicate, later):
            model.apply(msg)
        self.assertEqual(first.linear_acceleration, duplicate.linear_acceleration)
        self.assertEqual(first.angular_velocity, later.angular_velocity)
        self.assertEqual(first.linear_acceleration, later.linear_acceleration)
        self.assertEqual(first.linear_acceleration_covariance,
                         duplicate.linear_acceleration_covariance)
        self.assertAlmostEqual(first.linear_acceleration_covariance[0],
                               ACCEL_WHITE ** 2 / 0.01 + ACCEL_WALK ** 2 * 20 + 0.05 ** 2)
        self.assertAlmostEqual(later.angular_velocity_covariance[0],
                               GYRO_WHITE ** 2 / 0.01 + GYRO_WALK ** 2 * 120 + 0.005 ** 2)
        reset = sample(0)
        model.apply(reset)
        self.assertNotEqual(first.angular_velocity, reset.angular_velocity)
        self.assertEqual(first.angular_velocity_covariance, reset.angular_velocity_covariance)

    def test_seed_and_zero_bias(self):
        """Seeded runs repeat; zero standard deviations leave the values unchanged."""
        first, second, zero = sample(), sample(), sample()
        IMUNoiseModel(seed=3).apply(first)
        IMUNoiseModel(seed=3).apply(second)
        IMUNoiseModel(0., 0.).apply(zero)
        self.assertEqual(first.linear_acceleration, second.linear_acceleration)
        self.assertEqual(first.angular_velocity, second.angular_velocity)
        self.assertEqual(zero.linear_acceleration.z, 9.80665)
        self.assertEqual(zero.angular_velocity.x, 0.)

    def test_bias_distribution(self):
        """Between-run bias variance matches the configured per-axis sigma squared."""
        values = []
        for seed in range(2000):
            msg = sample()
            IMUNoiseModel(accel_startup_std=0.05, seed=seed).apply(msg)
            values.append(msg.linear_acceleration.x)
        self.assertAlmostEqual(statistics.mean(values), 0., delta=0.004)
        self.assertAlmostEqual(statistics.variance(values), 0.05 ** 2, delta=0.0003)

    def test_unknown_covariance_and_invalid_parameters(self):
        """Unknown covariance remains unknown, and invalid settings are rejected."""
        for raw in ([0.] * 9, [-1.] + [0.] * 8):
            self.assertEqual(corrected_covariance(raw, ACCEL_WHITE, ACCEL_WALK, 0., 0.05), raw)
        for params in ({'gyro_startup_std': -1.}, {'native_bias_prior_s': math.inf}, {'seed': -2}):
            with self.assertRaises(ValueError):
                IMUNoiseModel(**params)
