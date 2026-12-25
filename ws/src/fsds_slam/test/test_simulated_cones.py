import math
import time

from fs_msgs.msg import Cone, Track
from fsds_perception_msgs.msg import ConeDetections
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from std_msgs.msg import Header

from fsds_slam.cone_observation_model import ConeObservationModel
from fsds_slam.pose2d import Pose2D
from fsds_slam.simulated_cones import SimulatedCones


def test_visibility_boundaries():
    model = ConeObservationModel(15.0, 1.0, 0.0, 0.0)
    track = [(14.99, 0, 0), (15, 0, 1), (-1, 2, 2), (-1.01, 0, 3), (0, 0, 4)]
    assert [color for _, color in model.observe(track, Pose2D(0, 0, 0))] == [0, 2]


def test_repeatable_polar_noise():
    def observations(seed):
        model = ConeObservationModel(15.0, 1.0, 0.05, 0.007, seed)
        return list(model.observe([(5.0, 0.0, 1)], Pose2D(0, 0, 0)))

    assert observations(42) == observations(42)
    assert observations(42) != observations(43)
    point, _ = observations(42)[0]
    assert point.x != 5.0 and point.y != 0.0


def test_simulated_scan_over_ros():
    # Never inject fixture messages into a running bridge or perception graph.
    rclpy.init(args=['--ros-args', '-r', '/testing_only/track:=/test_slam/track',
                     '-r', '/testing_only/odom:=/test_slam/odom',
                     '-r', '/perception/sim/cones:=/test_slam/cones',
                     '-r', '/perception/sim/reset:=/test_slam/reset'])
    node = SimulatedCones(parameter_overrides=[
        Parameter('gaussian_noise_range_sigma', value=0.0),
        Parameter('gaussian_noise_bearing_sigma', value=0.0),
    ])
    driver = rclpy.create_node('test_cone_driver')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(driver)

    def wait_for(condition):
        deadline = time.monotonic() + 5
        while not condition():
            assert time.monotonic() < deadline, 'Timed out waiting for ROS messages'
            executor.spin_once(timeout_sec=0.05)

    try:
        scans, resets = [], []
        driver.create_subscription(ConeDetections, '/perception/sim/cones', scans.append, 10)
        driver.create_subscription(Header, '/perception/sim/reset', resets.append, 10)
        tracks = driver.create_publisher(Track, '/testing_only/track', 1)
        odom = driver.create_publisher(Odometry, '/testing_only/odom', 10)
        wait_for(lambda: tracks.get_subscription_count() and odom.get_subscription_count()
                 and node.output.get_subscription_count())
        msg = Odometry(child_frame_id='fsds/FSCar')
        msg.pose.pose.position.x = 10.0
        msg.pose.pose.position.y = 20.0
        msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = math.sqrt(0.5)
        node.on_odom(msg)
        assert node.next_scan_ns is None
        cone = Cone(color=Cone.YELLOW)
        cone.location.x, cone.location.y = 8.0, 25.0
        tracks.publish(Track(track=[cone]))
        wait_for(lambda: node.track is not None)
        msg.header.stamp.sec = 1
        odom.publish(msg)
        wait_for(lambda: scans)
        assert scans[0].header.frame_id == 'fsds/FSCar'
        detection, = scans[0].cones
        assert detection.location.x == pytest.approx(5.0)
        assert detection.location.y == pytest.approx(2.0)
        assert detection.color == Cone.YELLOW

        for ns in [0, 50_000_000, 99_999_999, 100_000_000]:
            msg.header.stamp.nanosec = ns
            odom.publish(msg)
        wait_for(lambda: len(scans) >= 2)
        assert scans[1].header.stamp.nanosec == 100_000_000
        assert not resets
        msg.pose.pose.position.x = 40.0
        msg.header.stamp.nanosec = 104_000_000
        odom.publish(msg)
        wait_for(lambda: len(scans) == 3 and resets)
        assert resets[0].stamp == scans[2].header.stamp == msg.header.stamp
        assert not scans[2].cones
    finally:
        executor.shutdown()
        driver.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
