"""Planar EKF with east/north position and velocity, heading, and yaw rate."""

import math

import numpy as np


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def imu_planar_measurement(quaternion, acceleration):
    """Return ENU heading and horizontal acceleration in the level vehicle frame."""
    x, y, z, w = quaternion / np.linalg.norm(quaternion)
    horizontal_rotation = np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
    ])
    yaw = math.atan2(horizontal_rotation[1, 0], horizontal_rotation[0, 0])
    # Gravity has no east/north component after rotating the IMU specific force.
    return yaw, rotation(yaw).T @ horizontal_rotation @ acceleration


class VelocityEKF:
    def __init__(self):
        self.state = np.zeros(6)  # east, north, yaw, east velocity, north velocity, yaw rate
        self.covariance = np.diag(np.square([1.0, 1.0, 0.1, 1.0, 1.0, 0.2]))
        self.acceleration = np.zeros(2)

    def predict(self, dt):
        yaw = self.state[2] + 0.5 * dt * self.state[5]
        acceleration = rotation(yaw) @ self.acceleration
        derivative = np.array([-acceleration[1], acceleration[0]])
        transition = np.eye(6)
        transition[:2, 3:5] = dt * np.eye(2)
        transition[:2, 2] = 0.5 * dt**2 * derivative
        transition[:2, 5] = 0.5 * dt * transition[:2, 2]
        transition[2, 5] = dt
        transition[3:5, 2] = dt * derivative
        transition[3:5, 5] = 0.5 * dt * transition[3:5, 2]

        self.state[:2] += dt * self.state[3:5] + 0.5 * dt**2 * acceleration
        self.state[2] += dt * self.state[5]
        self.state[3:5] += dt * acceleration
        self.covariance = transition @ self.covariance @ transition.T
        self.covariance += dt * np.diag(np.square([0.0, 0.0, 0.0, 1.2, 1.2, 0.8]))
        self.wrap_heading()

    def correct(self, residual, jacobian, variance):
        cross = self.covariance @ jacobian.T
        gain = np.linalg.solve(jacobian @ cross + variance, cross.T).T
        self.state += gain @ residual
        # Joseph form, as in the standalone odometry EKF.
        correction = np.eye(6) - gain @ jacobian
        self.covariance = correction @ self.covariance @ correction.T + gain @ variance @ gain.T
        self.wrap_heading()

    def wrap_heading(self):
        self.state[2] = math.remainder(self.state[2], math.tau)

    def body_velocity(self):
        world_to_body = rotation(self.state[2]).T
        velocity = world_to_body @ self.state[3:5]
        jacobian = np.zeros((2, 6))
        jacobian[:, 2] = [velocity[1], -velocity[0]]
        jacobian[:, 3:5] = world_to_body
        return velocity, jacobian

    def correct_wheels(self, speed, curvature, speed_sigma, steering_sigma):
        velocity, jacobian = self.body_velocity()
        self.correct([speed - velocity[0]], jacobian[:1], np.array([[speed_sigma**2]]))
        velocity, jacobian = self.body_velocity()
        yaw_rate_selector = np.eye(6)[5:6]
        self.correct(
            [curvature * velocity[0] - self.state[5]],
            yaw_rate_selector - curvature * jacobian[:1],
            np.array([[steering_sigma**2]]),
        )
