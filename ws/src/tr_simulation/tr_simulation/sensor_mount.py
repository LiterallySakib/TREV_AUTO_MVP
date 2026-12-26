"""Rigid sensor mounting geometry in the FSDS forward-left-up body frame."""

from collections import deque
import math


def normalize(q):
    """Normalize an xyzw quaternion; reject missing or invalid orientations."""
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('Invalid orientation quaternion')
    return tuple(value / norm for value in q)


def conjugate(q):
    """Invert a unit quaternion."""
    return (-q[0], -q[1], -q[2], q[3])


def cross(a, b):
    """Compute the three-dimensional cross product."""
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def add(a, b):
    """Add two three-dimensional vectors."""
    return tuple(x + y for x, y in zip(a, b))


def multiply(a, b):
    """Compose xyzw quaternions."""
    v = cross(a[:3], b[:3])
    return tuple(v[i] + a[3] * b[i] + b[3] * a[i] for i in range(3)) + (
        a[3] * b[3] - sum(x * y for x, y in zip(a[:3], b[:3])),)


def rotate(q, v):
    """Rotate a vector using a unit quaternion."""
    return multiply(multiply(q, (*v, 0.)), conjugate(q))[:3]


def rpy_quaternion(rpy_deg):
    """Return the sensor-to-body quaternion for fixed-axis roll/pitch/yaw."""
    roll, pitch, yaw = (math.radians(v) / 2.0 for v in rpy_deg)
    return multiply(multiply((0., 0., math.sin(yaw), math.cos(yaw)),
                             (0., math.sin(pitch), 0., math.cos(pitch))),
                    (math.sin(roll), 0., 0., math.cos(roll)))


def rotate_covariance(covariance, q):
    """Rotate a known covariance with R C R transpose; keep ROS sentinels."""
    if covariance[0] == -1.0 or not any(covariance):
        return list(covariance)
    columns = [rotate(q, axis) for axis in ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))]
    return [sum(columns[k][i] * covariance[3 * k + n] * columns[n][j]
                for k in range(3) for n in range(3))
            for i in range(3) for j in range(3)]


def lever_acceleration(position, omega, alpha):
    """Acceleration at a rigid offset: alpha cross r + omega cross (omega cross r)."""
    return add(cross(alpha, position), cross(omega, cross(omega, position)))


class SensorMount:
    """Configurable fixed sensor pose relative to the vehicle origin."""

    def __init__(self, frame, position=(0., 0., 0.), rpy_deg=(0., 0., 0.)):
        if not frame or len(position) != 3 or len(rpy_deg) != 3:
            raise ValueError('Mount requires a frame and three position/RPY values')
        if not all(math.isfinite(v) for v in (*position, *rpy_deg)):
            raise ValueError('Mount position and RPY must be finite')
        self.frame = frame
        self.position = tuple(position)
        self.rotation = normalize(rpy_quaternion(rpy_deg))

    def body_to_sensor(self, v):
        """Express a body-frame vector in the local sensor frame."""
        return rotate(conjugate(self.rotation), v)


class AttitudeHistory:
    """Use orientation from the raw simulator only for sensor geometry.

    Finite differences estimate angular velocity and acceleration without
    differentiating noisy gyroscope measurements. No truth is published.
    """

    def __init__(self):
        self.samples = deque(maxlen=2000)
        self.omega = (0., 0., 0.)
        self.alpha = (0., 0., 0.)
        self.interval = None

    def observe(self, stamp, q):
        """Record the raw attitude and estimate rotational motion."""
        if self.samples and stamp <= self.samples[-1][0]:
            if stamp == self.samples[-1][0]:
                return
            self.samples.clear()
            self.omega = self.alpha = (0., 0., 0.)
            self.interval = None
        if self.samples:
            previous_stamp, previous = self.samples[-1]
            dt = (stamp - previous_stamp) * 1e-9
            delta = normalize(multiply(conjugate(previous), q))
            if delta[3] < 0.0:
                delta = tuple(-v for v in delta)
            length = math.hypot(*delta[:3])
            scale = 2.0 * math.atan2(length, delta[3]) / (length * dt) if length else 0.
            omega = tuple(v * scale for v in delta[:3])
            self.alpha = (tuple((a - b) / ((dt + self.interval) / 2.0)
                                for a, b in zip(omega, self.omega))
                          if self.interval is not None else (0., 0., 0.))
            self.omega, self.interval = omega, dt
        self.samples.append((stamp, q))
        while len(self.samples) > 1 and stamp - self.samples[0][0] > 2_000_000_000:
            self.samples.popleft()

    def nearest(self, stamp, max_age_ns=100_000_000):
        """Return the closest recent attitude for a GPS acquisition timestamp."""
        if not self.samples:
            return None
        time, q = min(self.samples, key=lambda entry: abs(entry[0] - stamp))
        return q if abs(time - stamp) <= max_age_ns else None
