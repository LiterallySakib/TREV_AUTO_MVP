"""Exercise the node with real ROS messages, without requiring a running simulator."""

import math

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu, NavSatFix

from fsds_state_estimation.velocity_estimator import VelocityEstimator


@pytest.fixture
def make_node():
    nodes = []

    def create(mode='fsds'):
        rclpy.init(args=['--ros-args', '-p', f'sensor_mode:={mode}', '-p', 'noise_seed:=42'])
        node = VelocityEstimator()
        nodes.append(node)
        node.reorder_seconds = 0.0  # Flush a batch without waiting on wall time.
        return node

    yield create
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def imu(ms, yaw_rate=0.0):
    msg = Imu()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ms * 1_000_000, 10**9)
    msg.header.frame_id = 'base_link'
    msg.orientation_covariance[0] = -1.0
    msg.angular_velocity.z = yaw_rate
    return msg


def gss(ms, vx=8.0, vy=0.0):
    msg = TwistWithCovarianceStamped()
    msg.header.stamp = imu(ms).header.stamp
    msg.header.frame_id = 'base_link'
    msg.twist.twist.linear.x = vx
    msg.twist.twist.linear.y = vy
    return msg


def gps(ms, north):
    msg = NavSatFix()
    msg.header.stamp = imu(ms).header.stamp
    msg.latitude = north / 110574.0  # Near the equator, one degree of latitude in metres.
    return msg


def send(node, *messages):
    callbacks = {s.topic_name: s.callback for s in node.subscriptions}
    topics = {Imu: '/imu', TwistWithCovarianceStamped: '/gss', NavSatFix: '/gps'}
    for msg in messages:
        callbacks[topics[type(msg)]](msg)
    node.process_pending()


@pytest.mark.parametrize('mode', ['fsds', 'hardware'])
def test_no_wheel_or_truth_inputs(make_node, mode):
    node = make_node(mode)
    expected = {'/imu', '/gss', '/gps'}
    if mode == 'fsds':
        expected.add('/perception/sim/reset')
    assert {s.topic_name for s in node.subscriptions} == expected


def test_hardware_starts_moving_without_orientation(make_node):
    node = make_node('hardware')
    send(node, gss(100, 12.0, -0.4), imu(100))
    np.testing.assert_allclose(node.filter.body_velocity()[0], [12.0, -0.4])
    assert node.filter.covariance[3, 3] > 0.0


def test_sim_does_not_use_perfect_attitude_or_velocity(make_node):
    node = make_node()
    msg = imu(100)
    msg.orientation.z = msg.orientation.w = math.sqrt(0.5)
    msg.linear_acceleration.x = 2.0
    send(node, msg, gss(100))
    assert node.filter.state[2] == 0.0
    velocity = node.filter.body_velocity()[0]
    assert 0.0 < abs(velocity[1]) < 1.5
    assert 0.0 < abs(velocity[0] - 8.0) < 1.5


def test_noisy_gss_is_sampled_once_per_timestamp(make_node):
    node = make_node()
    send(node, imu(100), gss(100))
    before = node.filter.covariance.copy()
    send(node, gss(100, 9.0), gss(99))
    np.testing.assert_array_equal(node.filter.covariance, before)
    send(node, imu(120), gss(120))
    assert abs(node.filter.body_velocity()[0][1]) > 1e-6


def test_invalid_imu_and_gss_spike_cannot_move_estimate(make_node):
    node = make_node('hardware')
    send(node, imu(100), gss(100))
    bad = imu(120)
    bad.angular_velocity_covariance[0] = -1.0
    bad.angular_velocity.z = 0.15
    bad.orientation.w = 1.0
    send(node, bad, gss(130, 60.0), imu(140))
    np.testing.assert_allclose(node.filter.body_velocity()[0], [8.0, 0.0], atol=1e-6)
    assert node.filter.state[5] == 0.0


def test_large_gap_requires_fresh_speed(make_node):
    node = make_node('hardware')
    msg = imu(100)
    msg.linear_acceleration.x = 5.0
    send(node, msg, gss(100))
    send(node, imu(10100), gss(10110, 1.0))
    np.testing.assert_allclose(node.filter.body_velocity()[0], [1.0, 0.0])


def test_northbound_gps_does_not_require_absolute_heading(make_node):
    node = make_node('hardware')
    for i in range(1, 51):
        t = 100 * i
        send(node, imu(t), gss(t), gps(t, 0.8 * i))
    np.testing.assert_allclose(node.filter.body_velocity()[0], [8.0, 0.0], atol=0.02)
    send(node, imu(5100), gps(5100, 500.0))
    np.testing.assert_allclose(node.filter.body_velocity()[0], [8.0, 0.0], atol=0.02)
    # A plausible northward correction must affect forward speed.
    send(node, imu(5200), gps(5200, 43.6))
    assert node.filter.body_velocity()[0][0] > 8.01


def test_turn_with_no_gss_for_short_interval(make_node):
    node = make_node('hardware')
    for i in range(1, 51):
        msg = imu(i * 10, 0.5)
        msg.linear_acceleration.y = 4.0
        if i <= 30:
            send(node, msg, gss(i * 10))
        else:
            send(node, msg)
    np.testing.assert_allclose(node.filter.body_velocity()[0], [8.0, 0.0], atol=0.02)
    assert np.linalg.eigvalsh(node.filter.covariance).min() > 0.0


def test_mismatched_speed_frame_is_not_fused(make_node):
    node = make_node('hardware')
    wrong = gss(120, 9.0)
    wrong.header.frame_id = 'map'
    send(node, imu(100), gss(100), wrong)
    np.testing.assert_allclose(node.filter.body_velocity()[0], [8.0, 0.0])


def test_unframed_imu_cannot_define_output_axes(make_node):
    node = make_node('hardware')
    unframed = imu(100)
    unframed.header.frame_id = ''
    send(node, unframed, gss(100))
    send(node, imu(120), gss(120, 2.0))
    np.testing.assert_allclose(node.filter.body_velocity()[0], [2.0, 0.0])


def test_gps_noise_includes_stationary_origin(make_node):
    node = make_node()
    send(node, imu(100), gss(100, 0.0), gps(100, 0.0))
    assert 0.0 < np.linalg.norm(node.gps.origin_fix) < 5.0


def test_reported_speed_uncertainty_is_preserved(make_node):
    node = make_node('hardware')
    sample = gss(100, 15.0)
    sample.twist.covariance[0] = 4.0
    sample.twist.covariance[7] = 2.0
    send(node, imu(100), sample)
    _, jacobian = node.filter.body_velocity()
    np.testing.assert_allclose(
        jacobian @ node.filter.covariance @ jacobian.T, np.diag([4.0, 2.0])
    )


def test_invalid_future_sample_does_not_block_good_data(make_node):
    node = make_node('hardware')
    send(node, imu(100), gss(100))
    send(node, gss(50000, math.nan))
    send(node, imu(120), gss(120, 9.0))
    assert node.filter.body_velocity()[0][0] > 8.1


def test_simulated_acceleration_and_braking(make_node):
    node = make_node()
    errors = []
    for i in range(500):
        t = 20 * (i + 1)
        speed = min(10.0, min(i, 500 - i) * 0.1)
        msg = imu(t, 0.002)
        # Include a residual offset on both accelerometer channels.
        msg.linear_acceleration.x = (5.0 if i < 100 else -5.0 if i >= 400 else 0.0) + 0.1
        msg.linear_acceleration.y = -0.08
        send(node, msg, gss(t, speed))
        errors.append(node.filter.body_velocity()[0] - [speed, 0.0])
    assert np.all(np.sqrt(np.mean(np.square(errors), axis=0)) < 0.12)
