"""Fuse FSDS sensor topics and publish planar vehicle-frame velocity."""

import heapq
import itertools
import math
import time

import numpy as np
import rclpy
from fs_msgs.msg import WheelStates
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

from fsds_state_estimation.velocity_ekf import VelocityEKF, imu_planar_measurement


class VelocityEstimator(Node):
    def __init__(self):
        super().__init__('velocity_estimator')
        self.wheel_radius = self.positive_parameter('wheel_radius_m', 0.210)
        self.wheelbase = self.positive_parameter('wheelbase_m', 1.31)
        self.gss_sigma = self.positive_parameter('gss_sigma_m_s', 0.32)
        self.wheel_sigma = self.positive_parameter('wheel_speed_sigma_m_s', 0.45)
        self.gyro_sigma = self.positive_parameter('gyro_sigma_rad_s', 0.035)
        self.steering_sigma = self.positive_parameter('steering_yaw_rate_sigma_rad_s', 0.35)
        self.gps_sigma = self.positive_parameter('gps_min_position_sigma_m', 0.25)
        self.reorder_seconds = self.positive_parameter('reorder_seconds', 0.04)
        self.filter = VelocityEKF()
        self.pending = []
        self.sequence = itertools.count()
        self.last_stamps = {}
        self.stamp = None
        self.imu_stamp = None
        self.gps_origin = None
        self.frame_id = None

        self.output = self.create_publisher(
            TwistWithCovarianceStamped, '/state_estimation/velocity', 10
        )
        for topic, message_type, handler in (
            ('/imu', Imu, self.on_imu),
            ('/gss', TwistWithCovarianceStamped, self.on_gss),
            ('/gps', NavSatFix, self.on_gps),
            ('/wheel_states', WheelStates, self.on_wheels),
        ):
            self.create_subscription(
                message_type, topic, self.enqueue(topic, handler), qos_profile_sensor_data
            )
        self.create_timer(0.01, self.process_pending)

    def positive_parameter(self, name, default):
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def enqueue(self, topic, handler):
        def receive(message):
            stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            if stamp > 0:
                heapq.heappush(self.pending, (
                    stamp, next(self.sequence), time.monotonic(), topic, handler, message,
                ))
        return receive

    def process_pending(self):
        cutoff = time.monotonic() - self.reorder_seconds
        updated = False
        while self.pending and self.pending[0][2] <= cutoff:
            stamp, _, _, topic, handler, message = heapq.heappop(self.pending)
            if stamp <= self.last_stamps.get(topic, 0):
                continue
            if self.stamp is None and topic != '/imu':
                continue
            if self.stamp is not None and stamp < self.stamp:
                continue
            if self.stamp is not None and stamp > self.stamp:
                if stamp - self.imu_stamp > 500_000_000:
                    self.filter.acceleration.fill(0.0)
                self.filter.predict((stamp - self.stamp) / 1e9)
            if handler(message):
                updated = True
                self.last_stamps[topic] = stamp
                if topic == '/imu':
                    self.imu_stamp = stamp
            if self.frame_id is not None:
                self.stamp = stamp
        if updated:
            # A later event can advance the state even if its payload is unusable.
            self.publish_velocity()

    def on_imu(self, message):
        q = message.orientation
        a = message.linear_acceleration
        quaternion = np.array([q.x, q.y, q.z, q.w])
        acceleration = np.array([a.x, a.y, a.z])
        yaw_rate = message.angular_velocity.z
        if not np.isfinite([*quaternion, *acceleration, yaw_rate]).all():
            return False
        if np.linalg.norm(quaternion) < 1e-6:
            return False
        yaw, self.filter.acceleration = imu_planar_measurement(quaternion, acceleration)
        if self.stamp is None:
            self.filter.state[2] = yaw
            self.frame_id = message.header.frame_id or 'fsds/FSCar'
        self.filter.correct(
            [yaw_rate - self.filter.state[5]], np.eye(6)[5:6], np.array([[self.gyro_sigma**2]])
        )
        return True

    def on_gss(self, message):
        linear = message.twist.twist.linear
        observed = np.array([linear.x, linear.y])
        if not np.isfinite(observed).all():
            return False
        velocity, jacobian = self.filter.body_velocity()
        self.filter.correct(observed - velocity, jacobian, np.eye(2) * self.gss_sigma**2)
        return True

    def on_wheels(self, message):
        front_left, front_right = message.fl_steering_angle, message.fr_steering_angle
        rpm = [message.fl_rpm, message.fr_rpm, message.rl_rpm, message.rr_rpm]
        if not np.isfinite([*rpm, front_left, front_right]).all():
            return False
        rpm[0] *= math.cos(front_left)
        rpm[1] *= math.cos(front_right)
        speed = np.mean(rpm) * self.wheel_radius * math.tau / 60
        # FSDS wheel angles are positive for right turns, yaw is positive to the left.
        curvature = -math.tan((front_left + front_right) / 2) / self.wheelbase
        self.filter.correct_wheels(speed, curvature, self.wheel_sigma, self.steering_sigma)
        return True

    def on_gps(self, message):
        if message.status.status < NavSatStatus.STATUS_FIX:
            return False
        if not (-90 < message.latitude < 90 and -180 <= message.longitude <= 180):
            return False
        latitude, longitude = math.radians(message.latitude), math.radians(message.longitude)
        if self.gps_origin is None:
            self.gps_origin = (latitude, longitude, self.filter.state[:2].copy())
            return True
        lat0, lon0, offset = self.gps_origin
        eccentricity_sq = 6.69437999014e-3
        scale = math.sqrt(1 - eccentricity_sq * math.sin(lat0)**2)
        north = (latitude - lat0) * 6_378_137 * (1 - eccentricity_sq) / scale**3
        east = math.remainder(longitude - lon0, math.tau) * 6_378_137 * math.cos(lat0) / scale
        variances = [
            max(variance, self.gps_sigma**2) if math.isfinite(variance) else self.gps_sigma**2
            for variance in (message.position_covariance[0], message.position_covariance[4])
        ]
        self.filter.correct(offset + [east, north] - self.filter.state[:2],
                            np.eye(6)[:2], np.diag(variances))
        return True

    def publish_velocity(self):
        velocity, jacobian = self.filter.body_velocity()
        planar_covariance = jacobian @ self.filter.covariance @ jacobian.T
        covariance = np.eye(6) * 1e6  # Large uncertainty for unpublished axes.
        covariance[:2, :2] = planar_covariance
        message = TwistWithCovarianceStamped()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(self.stamp, 1_000_000_000)
        message.header.frame_id = self.frame_id
        message.twist.twist.linear.x, message.twist.twist.linear.y = map(float, velocity)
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
