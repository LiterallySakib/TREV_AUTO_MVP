"""Fuse IMU, body-frame ground speed and GPS on a locally level track."""

import heapq
import itertools
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Header

from fsds_state_estimation.local_gps import LocalGPS
from fsds_state_estimation.velocity_ekf import VelocityEKF


def valid_sample(message):
    """Reject invalid payloads before they can advance the filter clock."""
    if isinstance(message, Imu):
        a = message.linear_acceleration
        rate = message.angular_velocity.z
        return (bool(message.header.frame_id)
                and math.hypot(a.x, a.y) <= 60 and abs(rate) <= 10
                and message.linear_acceleration_covariance[0] >= 0
                and message.angular_velocity_covariance[0] >= 0
                and 0 <= message.angular_velocity_covariance[8] < math.inf)
    if isinstance(message, TwistWithCovarianceStamped):
        v = message.twist.twist.linear
        return (math.hypot(v.x, v.y) <= 80
                and all(0 <= message.twist.covariance[i] < math.inf for i in (0, 7)))
    return (message.status.status >= NavSatStatus.STATUS_FIX
            and -90 < message.latitude < 90 and -180 <= message.longitude <= 180
            and all(0 <= message.position_covariance[i] < math.inf for i in (0, 4)))


class VelocityEstimator(Node):
    def __init__(self):
        super().__init__('velocity_estimator')
        mode = self.declare_parameter('sensor_mode', 'fsds').value
        if mode not in ('fsds', 'hardware'):
            raise ValueError('sensor_mode must be fsds or hardware')
        seed = self.declare_parameter('noise_seed', -1).value
        self.rng = None
        if mode == 'fsds':
            self.rng = np.random.default_rng(None if seed == -1 else seed)
        self.gss_sigma = self.positive_parameter('gss_sigma_m_s', 0.32)
        self.gyro_sigma = self.positive_parameter('gyro_sigma_rad_s', 0.035)
        self.gps_sigma = self.positive_parameter('gps_min_position_sigma_m', 1.0)
        self.velocity_noise = self.positive_parameter('velocity_noise_density', 0.3)
        self.reorder_seconds = self.positive_parameter('reorder_seconds', 0.04)
        self.imu_timeout = self.positive_parameter('imu_timeout_s', 0.2) * 1e9
        self.gss_timeout = self.positive_parameter('gss_timeout_s', 0.5) * 1e9
        self.pending = []
        self.sequence = itertools.count()
        self.last_stamps = {}
        self.reset_stamp = 0
        self.reset_filter()

        self.output = self.create_publisher(
            TwistWithCovarianceStamped, '/state_estimation/velocity', 10
        )
        # Order equal timestamps IMU first, then speed, then position.
        for priority, (topic, message_type, handler) in enumerate((
            ('/imu', Imu, self.on_imu),
            ('/gss', TwistWithCovarianceStamped, self.on_gss),
            ('/gps', NavSatFix, self.on_gps),
        )):
            self.create_subscription(
                message_type, topic, self.enqueue(topic, priority, handler), qos_profile_sensor_data
            )
        self.create_timer(0.01, self.process_pending)
        if mode == 'fsds':
            self.create_subscription(Header, '/perception/sim/reset', self.on_reset, 10)
        self.get_logger().info(f'Velocity input mode: {mode}')

    def on_reset(self, msg):
        stamp = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
        if stamp <= self.reset_stamp:
            return
        self.reset_stamp = stamp
        self.pending.clear()
        self.last_stamps.clear()
        self.reset_filter()

    def reset_filter(self):
        self.filter = VelocityEKF(self.velocity_noise)
        self.gps = LocalGPS()
        self.stamp = None
        self.imu_stamp = None
        self.gss_stamp = None
        self.frame_id = None

    def positive_parameter(self, name, default):
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def enqueue(self, topic, priority, handler):
        def receive(message):
            stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            if stamp > 0 and stamp >= self.reset_stamp and valid_sample(message):
                heapq.heappush(self.pending, (
                    stamp, priority, next(self.sequence), time.monotonic(), topic, handler, message,
                ))
        return receive

    def process_pending(self):
        cutoff = time.monotonic() - self.reorder_seconds
        updated = False
        while self.pending and self.pending[0][3] <= cutoff:
            stamp, _, _, _, topic, handler, message = heapq.heappop(self.pending)
            if stamp <= self.last_stamps.get(topic, 0):
                continue
            if self.stamp is not None and stamp < self.stamp:
                continue
            imu_stale = self.imu_stamp is None or stamp - self.imu_stamp > self.imu_timeout
            gss_stale = self.gss_stamp is not None and stamp - self.gss_stamp > self.gss_timeout
            if imu_stale or gss_stale:
                if topic != '/imu':
                    continue
                self.reset_filter()
            if self.gss_stamp is None and topic == '/gps':
                continue
            if topic != '/gps' and self.frame_id and message.header.frame_id != self.frame_id:
                self.get_logger().warning(
                    f'Ignoring {topic} in {message.header.frame_id!r}, expected {self.frame_id!r}',
                    throttle_duration_sec=5,
                )
                continue
            # Mark even rejected innovations as seen. Repeated bridge messages
            # must not get another independent noise draw.
            self.last_stamps[topic] = stamp
            if self.gss_stamp is not None and stamp > self.stamp:
                self.filter.predict((stamp - self.stamp) / 1e9)
                self.stamp = stamp
            if handler(message):
                self.stamp = stamp
                if topic == '/imu':
                    self.imu_stamp = stamp
                elif topic == '/gss':
                    self.gss_stamp = stamp
                updated = True
        if updated and self.gss_stamp is not None:
            self.publish_velocity()

    def on_imu(self, message):
        # FSDS adds bias and noise to these channels, but its orientation is
        # exact. Require vehicle-aligned axes and never read the quaternion.
        a = message.linear_acceleration
        rate = message.angular_velocity.z
        variance = max(message.angular_velocity_covariance[8], self.gyro_sigma**2)
        if self.gss_stamp is None:
            self.frame_id = message.header.frame_id
            self.filter.state[5] = rate
            self.filter.covariance[5, 5] = variance
        elif not self.filter.correct(
            np.array([rate - self.filter.state[5]]), np.eye(6)[5:6], np.array([[variance]])
        ):
            return False
        self.filter.acceleration[:] = [a.x, a.y]
        return True

    def on_gss(self, message):
        linear = message.twist.twist.linear
        observed = np.array([linear.x, linear.y])
        variance = np.array([message.twist.covariance[i] for i in (0, 7)])
        if self.rng is not None:
            # FSDS publishes exact body velocity with a placeholder covariance.
            observed += self.rng.normal(0, self.gss_sigma, 2)
        covariance = np.diag(np.maximum(variance, self.gss_sigma**2))
        if self.gss_stamp is None:
            self.filter.initialize_speed(observed, covariance)
            return True
        velocity, jacobian = self.filter.body_velocity()
        return self.filter.correct(observed - velocity, jacobian, covariance)

    def on_gps(self, message):
        variance = np.array([message.position_covariance[i] for i in (0, 4)])
        position = self.gps.project(message.latitude, message.longitude)
        if self.rng is not None:
            # Include the first fix and stationary fixes in the noise model.
            position += self.rng.normal(0, self.gps_sigma, 2)
        return self.gps.update(self.filter, position, np.maximum(variance, self.gps_sigma**2))

    def publish_velocity(self):
        velocity, jacobian = self.filter.body_velocity()
        # Include the IMU-derived yaw rate at the same filter time as body velocity.
        twist_jacobian = np.vstack((jacobian, np.eye(6)[5]))
        covariance = np.eye(6) * 1e6  # Large uncertainty for unpublished axes.
        covariance[np.ix_([0, 1, 5], [0, 1, 5])] = (
            twist_jacobian @ self.filter.covariance @ twist_jacobian.T
        )
        message = TwistWithCovarianceStamped()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(self.stamp, 1_000_000_000)
        message.header.frame_id = self.frame_id
        message.twist.twist.linear.x, message.twist.twist.linear.y = map(float, velocity)
        message.twist.twist.angular.z = float(self.filter.state[5])
        message.twist.covariance = covariance.ravel().tolist()
        self.output.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VelocityEstimator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
