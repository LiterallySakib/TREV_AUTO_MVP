"""Tests for the hardware-independent IMU output."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from sensor_msgs.msg import Imu

from tr_simulation.fsds_adapter_node import FSDSAdapterNode
from tr_simulation.imu_noise_model import ACCEL_WALK, ACCEL_WHITE, GYRO_WALK, GYRO_WHITE
from tr_simulation.imu_noise_model import IMUNoiseModel
from tr_simulation.sensor_mount import AttitudeHistory, SensorMount
from tr_simulation.sensor_timing import SensorStream


def mock_adapter(publisher):
    """Supply the callback with its pure model components and an immediate stream."""
    return SimpleNamespace(imu_publisher=publisher, imu_noise=IMUNoiseModel(0., 0.),
                           imu_mount=SensorMount('imu_link'), imu_stream=SensorStream(),
                           attitude=AttitudeHistory())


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
    dt = 0.01
    accel_var = (ACCEL_WHITE / math.sqrt(dt) + ACCEL_WALK * math.sqrt(dt)) ** 2
    gyro_var = (GYRO_WHITE / math.sqrt(dt) + GYRO_WALK * math.sqrt(dt)) ** 2
    raw.linear_acceleration_covariance = [accel_var, 0., 0., 0., accel_var, 0., 0., 0., accel_var]
    raw.angular_velocity_covariance = [gyro_var, 0., 0., 0., gyro_var, 0., 0., 0., gyro_var]

    publisher = Mock()
    node = mock_adapter(publisher)
    FSDSAdapterNode.imu_callback(node, raw)
    publisher.publish.assert_called_once()
    output = publisher.publish.call_args.args[0]

    assert (output.orientation.x, output.orientation.y,
            output.orientation.z, output.orientation.w) == (0.0, 0.0, 0.0, 1.0)
    assert list(output.orientation_covariance) == [-1.0] + [0.0] * 8
    assert output.header.stamp == raw.header.stamp
    assert output.header.frame_id == 'imu_link'
    assert raw.header.frame_id == 'fsds/FSCar'
    assert output.linear_acceleration.x == raw.linear_acceleration.x
    assert output.linear_acceleration.y == raw.linear_acceleration.y
    assert math.isclose(output.linear_acceleration.z, 9.80665)
    assert output.angular_velocity == raw.angular_velocity
    for i in (0, 4, 8):
        assert math.isclose(output.linear_acceleration_covariance[i], ACCEL_WHITE ** 2 / dt)
        assert math.isclose(output.angular_velocity_covariance[i], GYRO_WHITE ** 2 / dt)
        assert raw.linear_acceleration_covariance[i] == accel_var
        assert raw.angular_velocity_covariance[i] == gyro_var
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
    node = mock_adapter(publisher)
    FSDSAdapterNode.imu_callback(node, raw)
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


def test_imu_duplicate_sample():
    """Publish a sample only once, but accept another timestamp or a clock reset."""
    raw = Imu()
    raw.orientation.w = 1.
    raw.header.stamp.sec = 5
    publisher = Mock()
    node = mock_adapter(publisher)
    FSDSAdapterNode.imu_callback(node, raw)
    FSDSAdapterNode.imu_callback(node, raw)
    publisher.publish.assert_called_once()
    raw.header.stamp.sec = 6
    FSDSAdapterNode.imu_callback(node, raw)
    raw.header.stamp.sec = 1
    FSDSAdapterNode.imu_callback(node, raw)
    assert publisher.publish.call_count == 3


def test_imu_mount_rotation():
    """A sensor rotated 90 degrees about z sees body-forward motion along -y."""
    raw = Imu()
    raw.orientation.w = 1.
    raw.linear_acceleration.x = 2.
    raw.linear_acceleration.z = -9.80665
    publisher = Mock()
    node = mock_adapter(publisher)
    node.imu_mount = SensorMount('imu_link', rpy_deg=(0., 0., 90.))
    FSDSAdapterNode.imu_callback(node, raw)
    output = publisher.publish.call_args.args[0]
    assert math.isclose(output.linear_acceleration.x, 0., abs_tol=1e-12)
    assert math.isclose(output.linear_acceleration.y, -2.)
    assert math.isclose(output.linear_acceleration.z, 9.80665)
