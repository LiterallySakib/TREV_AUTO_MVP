"""Planar EKF in a local frame aligned with the car at startup."""

import math

import numpy as np


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class VelocityEKF:
    def __init__(self, velocity_noise_density=0.3):
        self.state = np.zeros(6)  # local x, y, yaw, vx, vy, yaw rate
        self.covariance = np.diag(np.square([1.0, 1.0, 0.1, 1.0, 1.0, 0.2]))
        self.acceleration = np.zeros(2)
        self.process_noise = np.diag(np.square([
            0.0, 0.0, 0.0, velocity_noise_density, velocity_noise_density, 0.8
        ]))

    def initialize_speed(self, velocity, variance):
        # The initial direction is arbitrary. Its uncertainty rotates local
        # velocity too, so it must not inflate the measured body velocity.
        self.state[3:5] = velocity
        derivative = np.array([-velocity[1], velocity[0]])
        cross = self.covariance[2, 2] * derivative
        self.covariance[2, 3:5] = self.covariance[3:5, 2] = cross
        self.covariance[3:5, 3:5] = variance + np.outer(cross, derivative)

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
        self.covariance += dt * self.process_noise
        self.wrap_heading()

    def correct(self, residual, jacobian, variance):
        cross = self.covariance @ jacobian.T
        innovation = jacobian @ cross + variance
        # Reject isolated jumps relative to both sensor and prediction uncertainty.
        if residual @ np.linalg.solve(innovation, residual) > 25.0:
            return False
        gain = np.linalg.solve(innovation, cross.T).T
        self.state += gain @ residual
        # Joseph form, as in the standalone odometry EKF.
        correction = np.eye(6) - gain @ jacobian
        self.covariance = correction @ self.covariance @ correction.T + gain @ variance @ gain.T
        self.wrap_heading()
        return True

    def wrap_heading(self):
        self.state[2] = math.remainder(self.state[2], math.tau)

    def body_velocity(self):
        world_to_body = rotation(self.state[2]).T
        velocity = world_to_body @ self.state[3:5]
        jacobian = np.zeros((2, 6))
        jacobian[:, 2] = [velocity[1], -velocity[0]]
        jacobian[:, 3:5] = world_to_body
        return velocity, jacobian
