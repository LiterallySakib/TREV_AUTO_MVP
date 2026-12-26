"""Check simulated ground speed measurements independently of ROS."""

import statistics
import unittest

from tr_simulation.gss_noise_model import GSSNoiseModel
from tr_simulation.sensor_mount import SensorMount


class TestGSSNoiseModel(unittest.TestCase):
    """Exercise mounting, noise, scale stability and uncertainty."""

    def test_offset_and_rotation(self):
        """A forward offset gains lateral speed in a turn before sensor rotation."""
        mount = SensorMount('gss_link', (1., 0., 0.), (0., 0., 90.))
        values, cov = GSSNoiseModel(0., 0.).sample(0, mount, (4., 1., 5.), (0., 0., 2.))
        self.assertAlmostEqual(values[0], 3.)
        self.assertAlmostEqual(values[1], -4.)
        self.assertEqual([cov[i] for i in (0, 7, 14, 21, 28, 35)], [0., 0.] + [1e6] * 4)

    def test_scale_and_reset(self):
        """Scale errors are repeatable and fixed until the acquisition clock resets."""
        args = (SensorMount('gss_link'), (10., -2., 0.), (0., 0., 0.))
        model = GSSNoiseModel(0., 0.01, seed=3)
        first = model.sample(1, *args)
        self.assertEqual(first, GSSNoiseModel(0., 0.01, seed=3).sample(1, *args))
        self.assertEqual(first, model.sample(2, *args))
        self.assertNotEqual(first, model.sample(0, *args))
        self.assertAlmostEqual(first[1][0], 0.01)
        self.assertAlmostEqual(first[1][7], 0.0004)

    def test_white_noise(self):
        """Stationary x/y variance matches configured noise."""
        model = GSSNoiseModel(seed=42)
        args = (SensorMount('gss_link'), (0., 0., 0.), (0., 0., 0.))
        samples = [model.sample(i, *args)[0] for i in range(4000)]
        for axis in zip(*samples):
            self.assertAlmostEqual(statistics.mean(axis), 0., delta=0.02)
            self.assertAlmostEqual(statistics.variance(axis), 0.32 ** 2, delta=0.01)

    def test_invalid_parameters(self):
        """Reject invalid standard deviations and seeds."""
        for args in ({'scale_std': -1.}, {'white_std': float('nan')}, {'seed': -2}):
            with self.assertRaises(ValueError):
                GSSNoiseModel(**args)
