"""Test GPS adapter integration with the sensor timing and mount models."""

import math
from types import SimpleNamespace
from unittest.mock import Mock

from sensor_msgs.msg import NavSatFix, NavSatStatus

from tr_simulation.fsds_adapter_node import FSDSAdapterNode
from tr_simulation.gps_noise_model import GPSNoiseModel, native_position_covariance
from tr_simulation.sensor_mount import AttitudeHistory, SensorMount, rpy_quaternion
from tr_simulation.sensor_timing import SensorStream, stamp_ns


def create_adapter(enabled=True, latency=0.):
    """Construct the callback's dependencies with deterministic zero added noise."""
    return SimpleNamespace(gps_publisher=Mock(), gps_noise_enabled=enabled,
                           gps_noise=GPSNoiseModel(0., 0., 0., 0.),
                           gps_stream=SensorStream(latency), gps_mount=SensorMount('gps_link'),
                           attitude=AttitudeHistory())


def raw_fix():
    """Return a native FSDS fix with the simulator's reported covariance."""
    msg = NavSatFix()
    msg.header.frame_id = 'fsds/FSCar'
    msg.header.stamp.sec = 10
    msg.latitude, msg.longitude, msg.altitude = 45., -75., 100.
    msg.position_covariance = [0.0016, 0., 0., 0., 0.0016, 0., 0., 0., 0.0016]
    return msg


def test_gps_covariance_when_noise_disabled():
    """Correct covariance and frame even when additional GPS noise is disabled."""
    node = create_adapter(enabled=False)
    raw = raw_fix()
    FSDSAdapterNode.gps_callback(node, raw)
    output = node.gps_publisher.publish.call_args.args[0]
    assert output.header.stamp == raw.header.stamp
    assert output.header.frame_id == 'gps_link'
    assert raw.header.frame_id == 'fsds/FSCar'
    assert output.latitude == raw.latitude and output.longitude == raw.longitude
    assert list(output.position_covariance) == native_position_covariance(raw.position_covariance)
    FSDSAdapterNode.gps_callback(node, raw)
    node.gps_publisher.publish.assert_called_once()


def test_gps_antenna_offset():
    """Project a nonzero antenna offset from the car frame into ENU."""
    node = create_adapter()
    node.gps_mount = SensorMount('gps_link', position=(1., 0., 0.))
    raw = raw_fix()
    node.attitude.observe(stamp_ns(raw), rpy_quaternion((0., 0., 90.)))
    FSDSAdapterNode.gps_callback(node, raw)
    output = node.gps_publisher.publish.call_args.args[0]
    assert output.latitude > raw.latitude
    assert math.isclose(output.longitude, raw.longitude, abs_tol=1e-12)
    assert output.altitude == raw.altitude


def test_gps_delay_and_status():
    """Delay a no-fix message unchanged in status, and preserve acquisition time."""
    node = create_adapter(latency=0.1)
    raw = raw_fix()
    raw.status.status = NavSatStatus.STATUS_NO_FIX
    FSDSAdapterNode.gps_callback(node, raw)
    node.gps_publisher.publish.assert_not_called()
    due, queued = node.gps_stream.pending[0]
    assert queued.status.status == NavSatStatus.STATUS_NO_FIX
    assert queued.header.stamp == raw.header.stamp
    assert node.gps_stream.ready(due - 1) == []
    assert node.gps_stream.ready(due) == [queued]
