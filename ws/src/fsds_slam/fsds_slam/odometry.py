"""Align asynchronous scans to body twists and integrate between graph poses."""
from collections import deque
from dataclasses import dataclass
import math

MAX_TRAIL_POSES = 1200


@dataclass(frozen=True)
class Twist:
    stamp: int  # nanoseconds
    vx: float
    vy: float
    wz: float
    variances: tuple[float, float, float]

    def at(self, other, stamp):
        if stamp == other.stamp:
            return other
        f = (stamp - self.stamp) / (other.stamp - self.stamp)
        return Twist(stamp, self.vx + f * (other.vx - self.vx), self.vy + f * (other.vy - self.vy),
                     self.wz + f * (other.wz - self.wz),
                     tuple(a + f * (b - a) for a, b in zip(self.variances, other.variances)))


class MotionBuffer:
    """Monotonic EKF samples, with bounded space for early or delayed cone scans."""

    def __init__(self, timeout_ns):
        self.timeout_ns = timeout_ns
        self.samples = deque()
        self.scans = {}
        self.committed = None

    def add_twist(self, sample):
        """Return True if a gap requires a new graph origin."""
        gap = False
        if self.samples:
            elapsed = sample.stamp - self.samples[-1].stamp
            if elapsed <= 0:
                return False
            if elapsed > self.timeout_ns:
                self.samples.clear()
                self.committed = None
                gap = True
        self.samples.append(sample)
        return gap

    def add_scan(self, stamp, cones):
        if self.committed is not None and stamp <= self.committed:
            return
        self.scans.setdefault(stamp, cones)
        if len(self.scans) > 32:
            del self.scans[min(self.scans)]

    def ready(self):
        while self.samples:
            start, end = self.samples[0].stamp, self.samples[-1].stamp
            stamp = min(self.scans, default=None)
            if stamp is not None and stamp < start:
                del self.scans[stamp]
                continue
            # Allow 50 ms for late scans before committing a motion-only pose.
            # A missing scan must not count as an empty scan for loop closure.
            if end - start >= 150_000_000 and (stamp is None or stamp > start + 150_000_000):
                stamp, cones = start + 100_000_000, None
            elif stamp is not None and stamp <= end:
                cones = self.scans.pop(stamp)
            else:
                break
            delta, variances = self._integrate(stamp)
            self.committed = stamp
            yield stamp, (stamp - start) / 1e9, delta, variances, cones

    def _integrate(self, stamp):
        x = y = yaw = 0.0
        variances = self.samples[0].variances
        while self.samples[0].stamp < stamp:
            a = self.samples.popleft()
            b = self.samples[0]
            if b.stamp > stamp:
                b = a.at(b, stamp)
                self.samples.appendleft(b)
            dt = (b.stamp - a.stamp) / 1e9
            turn = (a.wz + b.wz) * dt / 2
            # Exponential of the midpoint body twist, including lateral motion.
            scale = math.sin(turn / 2) / (turn / 2) if turn else 1.0
            dx = (a.vx + b.vx) * dt * scale / 2
            dy = (a.vy + b.vy) * dt * scale / 2
            c, s = math.cos(yaw + turn / 2), math.sin(yaw + turn / 2)
            x += c * dx - s * dy
            y += s * dx + c * dy
            yaw += turn
            # Consecutive EKF estimates share information. Do not treat them as independent.
            variances = tuple(map(max, variances, b.variances))
        return (x, y, yaw), variances
