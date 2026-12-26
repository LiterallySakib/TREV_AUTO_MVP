"""Check the GSS message contract and delayed delivery."""

from types import SimpleNamespace
from unittest.mock import Mock, patch

from geometry_msgs.msg import TwistWithCovarianceStamped

from tr_simulation.fsds_adapter_node import FSDSAdapterNode
from tr_simulation.gss_noise_model import GSSNoiseModel
from tr_simulation.sensor_mount import SensorMount
from tr_simulation.sensor_timing import SensorStream


def test_gss_callback():
    """Publish one delayed x/y measurement without exposing other truth channels."""
    node = SimpleNamespace(gss_stream=SensorStream(0.01), gss_mount=SensorMount('gss_link'),
                           gss_noise=GSSNoiseModel(0., 0.), gss_publisher=Mock(),
                           imu_stream=SensorStream(), imu_publisher=Mock(),
                           gps_stream=SensorStream(), gps_publisher=Mock())
    raw = TwistWithCovarianceStamped()
    raw.header.stamp.sec = 7
    raw.header.frame_id = 'fsds/FSCar'
    v, w = raw.twist.twist.linear, raw.twist.twist.angular
    v.x, v.y, v.z = 5., -1., 3.
    w.x, w.y, w.z = 1., 2., 3.
    with patch('tr_simulation.fsds_adapter_node.time.monotonic_ns',
               side_effect=[0, 1, 9_999_999, 10_000_000]):
        FSDSAdapterNode.gss_callback(node, raw)
        FSDSAdapterNode.gss_callback(node, raw)
        FSDSAdapterNode.flush_delayed(node)
        node.gss_publisher.publish.assert_not_called()
        FSDSAdapterNode.flush_delayed(node)
    node.gss_publisher.publish.assert_called_once()
    assert not node.gss_stream.pending
    output = node.gss_publisher.publish.call_args.args[0]
    assert output.header.stamp == raw.header.stamp
    assert output.header.frame_id == 'gss_link'
    linear, angular = output.twist.twist.linear, output.twist.twist.angular
    assert (linear.x, linear.y, linear.z) == (5., -1., 0.)
    assert (angular.x, angular.y, angular.z) == (0., 0., 0.)
    assert list(output.twist.covariance)[::7] == [0., 0.] + [1e6] * 4
    assert raw.header.frame_id == 'fsds/FSCar' and v.z == 3. and w.z == 3.
