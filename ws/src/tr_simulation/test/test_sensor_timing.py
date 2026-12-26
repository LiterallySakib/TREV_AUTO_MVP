"""Test duplicate rejection and latency with deterministic clocks."""

import unittest

from tr_simulation.sensor_timing import SensorStream


class TestSensorTiming(unittest.TestCase):
    """Verify scheduling, timestamps and resets without ROS timers."""

    def test_latency_and_order(self):
        """Delay each measurement while keeping the original object and order."""
        stream = SensorStream(0.1)
        messages = [{'stamp': 1}, {'stamp': 2}]
        self.assertTrue(stream.accept(1))
        self.assertEqual(stream.enqueue(messages[0], 0), [])
        self.assertTrue(stream.accept(2))
        self.assertEqual(stream.enqueue(messages[1], 10_000_000), [])
        self.assertEqual(stream.ready(99_999_999), [])
        self.assertEqual(stream.ready(100_000_000), [messages[0]])
        self.assertEqual(stream.ready(110_000_000), [messages[1]])

    def test_duplicate_and_reset(self):
        """A duplicate cannot enter the queue; a reset discards stale measurements."""
        stream = SensorStream(0.1)
        self.assertTrue(stream.accept(10))
        stream.enqueue('old', 0)
        self.assertFalse(stream.accept(10))
        self.assertTrue(stream.accept(0))
        self.assertEqual(stream.ready(1_000_000_000), [])

    def test_zero_and_invalid_latency(self):
        """Zero latency publishes immediately; negative latency is rejected."""
        stream = SensorStream()
        self.assertEqual(stream.enqueue('immediate', 0), ['immediate'])
        with self.assertRaises(ValueError):
            SensorStream(-0.1)
