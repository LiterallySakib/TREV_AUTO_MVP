"""Unique acquisition timestamps and simulated transport latency."""

from collections import deque
import math


def stamp_ns(msg):
    """Return the original ROS acquisition timestamp in nanoseconds."""
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class SensorStream:
    """Queue unique measurements for release using a monotonic clock."""

    def __init__(self, latency_s=0.0):
        if not math.isfinite(latency_s) or latency_s < 0.0:
            raise ValueError('Sensor latency must be finite and nonnegative')
        self.latency_ns = round(latency_s * 1e9)
        self.last_stamp = None
        self.pending = deque()

    def accept(self, stamp):
        """Reject duplicates and clear delayed data on a simulator clock reset."""
        if stamp == self.last_stamp:
            return False
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.pending.clear()
        self.last_stamp = stamp
        return True

    def enqueue(self, msg, now_ns):
        """Schedule a message without modifying its header timestamp."""
        self.pending.append((now_ns + self.latency_ns, msg))
        return self.ready(now_ns)

    def ready(self, now_ns):
        """Return all due messages in acquisition order."""
        messages = []
        while self.pending and self.pending[0][0] <= now_ns:
            messages.append(self.pending.popleft()[1])
        return messages
