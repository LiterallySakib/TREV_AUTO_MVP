"""Unit tests for the simulator GPS position error model."""

import math
import statistics
import unittest

from tr_simulation.gps_noise_model import GPSNoiseModel, GPS_PROFILES
from tr_simulation.gps_noise_model import native_position_covariance, offset_position


class TestGPSNoiseModel(unittest.TestCase):
    """Check error generation, ENU conversion and covariance reporting."""

    def test_seed_and_duplicate_fix(self):
        """A duplicate timestamp must not consume a second noise sample."""
        a = GPSNoiseModel(seed=7)
        b = GPSNoiseModel(seed=7)
        self.assertEqual(a.sample(1_000_000_000), b.sample(1_000_000_000))
        self.assertIsNone(a.sample(1_000_000_000))
        self.assertEqual(a.sample(1_100_000_000), b.sample(1_100_000_000))
        self.assertIsNotNone(a.sample(0))  # Accept a simulator clock reset.

    def test_zero_noise(self):
        """Zero standard deviations leave the original measurement unchanged."""
        model = GPSNoiseModel(0.0, 0.0, 0.0, 0.0, seed=1)
        self.assertEqual(model.sample(0), (0.0, 0.0, 0.0))
        self.assertEqual(model.sample(100_000_000), (0.0, 0.0, 0.0))
        covariance = [0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.09]
        self.assertEqual(model.position_covariance(covariance),
                         native_position_covariance(covariance))

    def test_covariance(self):
        """Report the added white and stationary bias variances per ENU axis."""
        model = GPSNoiseModel()
        native = [0.0016, 0.0, 0.0, 0.0, 0.0016, 0.0, 0.0, 0.0, 0.0016]
        result = model.position_covariance(native)
        self.assertAlmostEqual(result[0], 1.0 + (0.0016 / 18.) ** 2)
        self.assertAlmostEqual(result[4], 1.0 + (0.0016 / 18.) ** 2)
        self.assertAlmostEqual(result[8], 4.0 + (0.0016 / 9.) ** 2)
        self.assertEqual(native[0], 0.0016)  # Input covariance is not mutated.

    def test_profiles(self):
        """RTK has centimetre-scale marginal uncertainty rather than metre-scale."""
        native = [0.0016, 0., 0., 0., 0.0016, 0., 0., 0., 0.0016]
        standalone = GPSNoiseModel(**GPS_PROFILES['standalone'])
        rtk = GPSNoiseModel(**GPS_PROFILES['rtk'])
        self.assertAlmostEqual(standalone.position_covariance(native)[0],
                               1.0 + (0.0016 / 18.) ** 2)
        self.assertAlmostEqual(rtk.position_covariance(native)[0],
                               0.02 ** 2 + 0.03 ** 2 + (0.0016 / 18.) ** 2)
        self.assertLess(math.sqrt(rtk.position_covariance(native)[0]), 0.04)

    def test_native_covariance(self):
        """The FSDS source uses the squared dilution divided by 18 or 9 as sigma."""
        native = [0.0016, 0., 0., 0., 0.0016, 0., 0., 0., 0.0016]
        result = native_position_covariance(native)
        self.assertAlmostEqual(result[0], (0.04 ** 2 / 18.) ** 2, places=15)
        self.assertAlmostEqual(result[8], (0.04 ** 2 / 9.) ** 2, places=15)
        self.assertEqual(native_position_covariance([0.] * 9), result)

    def test_white_noise_and_bias(self):
        """Verify marginal variance and distinguish jitter from persistent bias."""
        model = GPSNoiseModel(seed=123)
        samples = [model.sample(i * 300_000_000_000)[0] for i in range(6000)]
        self.assertAlmostEqual(statistics.mean(samples), 0.0, delta=0.05)
        self.assertAlmostEqual(statistics.stdev(samples), 1.0, delta=0.05)

        bias_model = GPSNoiseModel(white_xy=0.0, bias_xy=0.8, seed=123)
        white_model = GPSNoiseModel(white_xy=0.8, bias_xy=0.0, seed=123)
        bias = [bias_model.sample(i * 100_000_000)[0] for i in range(6000)]
        white = [white_model.sample(i * 100_000_000)[0] for i in range(6000)]
        self.assertGreater(statistics.correlation(bias[:-1], bias[1:]), 0.9)
        self.assertLess(abs(statistics.correlation(white[:-1], white[1:])), 0.05)

    def test_enu_conversion(self):
        """East, north and up offsets map to longitude, latitude and altitude."""
        lat, lon, altitude = offset_position(45.0, -75.0, 100.0, 1.0, 1.0, 2.0)
        self.assertGreater(lat, 45.0)
        self.assertGreater(lon, -75.0)
        self.assertAlmostEqual(math.radians(lat - 45.0) * 6_367_382.0, 1.0, places=6)
        self.assertAlmostEqual(math.radians(lon + 75.0) * 4_517_590.9, 1.0, places=6)
        self.assertEqual(altitude, 102.0)

    def test_invalid_parameters(self):
        """Reject negative sigmas and nonpositive correlation times."""
        with self.assertRaises(ValueError):
            GPSNoiseModel(white_xy=-0.1)
        with self.assertRaises(ValueError):
            GPSNoiseModel(correlation_time_s=0.0)


if __name__ == '__main__':
    unittest.main()
