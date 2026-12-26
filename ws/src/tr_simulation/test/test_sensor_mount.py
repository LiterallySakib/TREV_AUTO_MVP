"""Test the rigid sensor geometry independently of ROS."""

import math
import unittest

from tr_simulation.sensor_mount import AttitudeHistory, SensorMount, conjugate
from tr_simulation.sensor_mount import lever_acceleration, rotate, rotate_covariance, rpy_quaternion


class TestSensorMount(unittest.TestCase):
    """Check orientation, offsets and covariance rotation."""

    def test_zero_mount(self):
        """The centered aligned mount has no effect on the measurements."""
        mount = SensorMount('imu_link')
        self.assertEqual(mount.body_to_sensor((1., 2., 3.)), (1., 2., 3.))
        self.assertEqual(lever_acceleration(mount.position, (1., 2., 3.), (3., 2., 1.)),
                         (0., 0., 0.))

    def test_antenna_lever_arm(self):
        """A forward offset projects to north when the vehicle faces north."""
        result = rotate(rpy_quaternion((0., 0., 90.)), (1., 0., 0.))
        self.assertAlmostEqual(result[0], 0.)
        self.assertAlmostEqual(result[1], 1.)

    def test_rotational_acceleration(self):
        """A forward lever arm experiences centripetal and tangential acceleration."""
        result = lever_acceleration((1., 0., 0.), (0., 0., 2.), (0., 0., 3.))
        self.assertEqual(result, (-4., 3., 0.))

    def test_covariance_rotation(self):
        """Rotated sensor axes rotate unequal variances and preserve unknown covariance."""
        q = conjugate(rpy_quaternion((0., 0., 90.)))
        result = rotate_covariance([1., 0., 0., 0., 2., 0., 0., 0., 3.], q)
        for actual, expected in zip(result, [2., 0., 0., 0., 1., 0., 0., 0., 3.]):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(rotate_covariance([-1.] + [0.] * 8, q), [-1.] + [0.] * 8)

    def test_attitude_history(self):
        """Recover a constant angular rate from attitude and reset on time jump."""
        history = AttitudeHistory()
        for i in range(4):
            history.observe(i * 10_000_000, rpy_quaternion((0., 0., math.degrees(i * 0.02))))
        self.assertAlmostEqual(history.omega[2], 2.)
        self.assertAlmostEqual(history.alpha[2], 0.)
        self.assertIsNotNone(history.nearest(20_000_000))
        self.assertIsNone(history.nearest(1_000_000_000))
        history.observe(0, (0., 0., 0., 1.))
        self.assertEqual(history.omega, (0., 0., 0.))
        self.assertEqual(len(history.samples), 1)

    def test_invalid_mount(self):
        """Reject invalid mounting parameters."""
        with self.assertRaises(ValueError):
            SensorMount('imu_link', position=(0., 0.))
        with self.assertRaises(ValueError):
            SensorMount('imu_link', rpy_deg=(0., math.nan, 0.))
