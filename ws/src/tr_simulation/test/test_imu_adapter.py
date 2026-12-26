"""Tests for the hardware-independent IMU output."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from sensor_msgs.msg import Imu

from tr_simulation.fsds_adapter_node import FSDSAdapterNode


def test_imu_orientation_unavailable():
    """Correct gravity and strip orientation without altering the raw message."""
    raw = Imu()
    raw.header.frame_id = 'fsds/FSCar'
    raw.header.stamp.sec = 10
    raw.orientation.z = 0.6
    raw.orientation.w = 0.8
    raw.linear_acceleration.x = 1.2
    raw.linear_acceleration.z = -9.80665
    raw.angular_velocity.z = 0.3
    raw.linear_acceleration_covariance[0] = 0.01
    raw.angular_velocity_covariance[8] = 0.02

    publisher = Mock()
    FSDSAdapterNode.imu_callback(SimpleNamespace(imu_publisher=publisher), raw)
    publisher.publish.assert_called_once()
    output = publisher.publish.call_args.args[0]

    assert (output.orientation.x, output.orientation.y,
            output.orientation.z, output.orientation.w) == (0.0, 0.0, 0.0, 1.0)
    assert list(output.orientation_covariance) == [-1.0] + [0.0] * 8
    assert output.header == raw.header
    assert output.linear_acceleration.x == raw.linear_acceleration.x
    assert output.linear_acceleration.y == raw.linear_acceleration.y
    assert math.isclose(output.linear_acceleration.z, 9.80665)
    assert output.angular_velocity == raw.angular_velocity
    assert list(output.linear_acceleration_covariance) == list(raw.linear_acceleration_covariance)
    assert list(output.angular_velocity_covariance) == list(raw.angular_velocity_covariance)
    assert raw.orientation.z == 0.6
    assert raw.orientation.w == 0.8
    assert raw.orientation_covariance[0] == 0.0
    assert raw.linear_acceleration.z == -9.80665


def test_imu_gravity_correction_on_incline():
    """Correct the body-frame gravity projection without reversing motion."""
    raw = Imu()
    # Pitch +30 degrees: world-up in body coordinates is (-0.5, 0, sqrt(3)/2).
    raw.orientation.y = math.sin(math.pi / 12.0)
    raw.orientation.w = math.cos(math.pi / 12.0)
    g = 9.80665
    # FSDS's incorrect gravity contribution plus 2 m/s^2 forward motion.
    raw.linear_acceleration.x = 2.0 + g / 2.0
    raw.linear_acceleration.y = 0.3
    raw.linear_acceleration.z = -g * math.sqrt(3.0) / 2.0

    publisher = Mock()
    FSDSAdapterNode.imu_callback(SimpleNamespace(imu_publisher=publisher), raw)
    output = publisher.publish.call_args.args[0]
    assert math.isclose(output.linear_acceleration.x, 2.0 - g / 2.0)
    assert math.isclose(output.linear_acceleration.y, 0.3)
    assert math.isclose(output.linear_acceleration.z, g * math.sqrt(3.0) / 2.0)


def test_imu_gravity_correction_invalid_orientation():
    """Do not publish a wrongly corrected sample when orientation is invalid."""
    raw = Imu()
    raw.orientation.x = raw.orientation.y = raw.orientation.z = raw.orientation.w = 0.0
    publisher = Mock()
    logger = Mock()
    node = SimpleNamespace(imu_publisher=publisher, get_logger=lambda: logger)
    FSDSAdapterNode.imu_callback(node, raw)
    publisher.publish.assert_not_called()
    logger.warning.assert_called_once()
