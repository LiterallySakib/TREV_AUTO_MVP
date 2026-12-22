import math

import pytest

from fsds_slam.odometry import MotionBuffer, Twist


def twist(ms, vx=5.0, vy=0.0, wz=0.0):
    return Twist(ms * 10**6, vx, vy, wz, (0.1, 0.1, 0.01))


def test_constant_turn_and_lateral_motion():
    motion = MotionBuffer(200_000_000)
    for ms in range(0, 101, 10):
        motion.add_twist(twist(ms, 5.0, -2.0, 1.0))
    motion.add_scan(100_000_000, [])
    (_, dt, delta, _, cones), = motion.ready()
    assert dt == 0.1 and cones == []
    s, c = math.sin(0.1), 1 - math.cos(0.1)
    assert delta == pytest.approx((5 * s + 2 * c, 5 * c - 2 * s, 0.1))


def test_out_of_order_scans_interpolate_and_preserve_rest_of_interval():
    motion = MotionBuffer(200_000_000)
    motion.add_scan(100_000_000, ['second'])
    motion.add_scan(50_000_000, ['first'])
    motion.add_scan(50_000_000, ['duplicate'])
    motion.add_twist(twist(0, 0.0))
    assert not list(motion.ready())
    motion.add_twist(twist(100, 10.0))
    first, second = motion.ready()
    assert first[2][0] == pytest.approx(0.125)
    assert second[2][0] == pytest.approx(0.375)
    assert first[4] == ['first'] and second[4] == ['second']
    motion.add_scan(90_000_000, ['late'])
    motion.add_twist(twist(100, 70.0))
    motion.add_twist(twist(80, 70.0))
    assert not list(motion.ready())
    assert motion.samples[-1].vx == 10.0


def test_missing_scans_and_velocity_gap():
    motion = MotionBuffer(200_000_000)
    motion.add_twist(twist(100))
    motion.add_twist(twist(250))
    (stamp, _, delta, _, cones), = motion.ready()
    assert stamp == 200_000_000 and cones is None
    assert delta == pytest.approx((0.5, 0, 0))
    motion.add_scan(300_000_000, ['stale'])
    assert motion.add_twist(twist(900))
    assert not list(motion.ready())
    motion.add_twist(twist(1000))
    motion.add_scan(1_000_000_000, [])
    (_, dt, delta, _, _), = motion.ready()
    assert dt == 0.1
    assert delta == pytest.approx((0.5, 0, 0))
