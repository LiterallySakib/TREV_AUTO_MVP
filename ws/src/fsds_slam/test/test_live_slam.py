"""Exercise the actual EKF, ROS messages and persistent GTSAM process together."""
import math
import time

from fs_msgs.msg import Cone, Track
from fsds_perception_msgs.msg import ConeDetections
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Header
from visualization_msgs.msg import Marker, MarkerArray

from fsds_slam.simulated_cones import SimulatedCones
from fsds_slam.slam_node import GraphWorker, SlamNode, timestamp
from fsds_state_estimation.velocity_estimator import VelocityEstimator


def test_cones_correct_motion_and_reset_clears_map():
    worker = GraphWorker()
    try:
        cones = [(4.5, 1.1, 1), (6.0, -1.0, 0), (8.0, 2.0, 1), (10.0, -2.0, 0)]
        worker.update(0, None, None, cones, False)
        observed = [(x - 1.0, y, color) for x, y, color in cones]
        pose, _, landmarks, _, trail = worker.update(0.1, [1.2, 0, 0], [0.25, 0.25, 0.001], observed, False, 2)
        assert trail == [[0, 0, 0], pose]
        assert 1.0 <= pose[0] < 1.15
        assert len(landmarks) == len(cones)
        pose, _, landmarks, frozen, trail = worker.update(0, None, None, None, True, 1)
        assert trail == [[0, 0, 0]]
        assert pose == [0, 0, 0] and not landmarks and not frozen
    finally:
        worker.close()


def test_frozen_scene_survives_velocity_gap_and_late_viewer():
    topics = ('state_estimation/velocity', 'perception/sim/cones', 'slam/pose', 'slam/cone_map',
              'slam/map_frozen', 'slam/markers', 'slam/path', 'slam/observations', 'slam/origin',
              'perception/sim/reset', 'tf')
    args = ['--ros-args']
    for topic in topics:
        args.extend(['-r', f'/{topic}:=/test_frozen_slam/{topic}'])
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    slam = SlamNode()
    viewer = rclpy.create_node('late_viewer')
    executor.add_node(slam)
    executor.add_node(viewer)
    try:
        worker_process = slam.worker.process
        cones = []
        for x, y in [(3, -2), (4, 1.8), (6, -2.2), (7, 1.9), (9, -2.3), (10, 1.85), (13, -2.2)]:
            cone = Cone(color=Cone.BLUE)
            cone.location.x, cone.location.y = float(x), float(y)
            cones.append(cone)
        # No viewer is connected while the graph verifies the returning scan.
        for i in range(22):
            assert not slam.map_frozen
            speed = TwistWithCovarianceStamped()
            speed.header.frame_id = 'fsds/FSCar'
            stamp = 10**9 + i * 100_000_000
            speed.header.stamp.sec, speed.header.stamp.nanosec = divmod(stamp, 10**9)
            scan = ConeDetections(header=speed.header, cones=cones if i in (0, 21) else [])
            slam.on_scan(scan)
            slam.on_velocity(speed)
        assert slam.map_frozen
        assert slam.worker is None and worker_process.returncode == 0

        poses, maps, states, paths, scenes, scans = [], [], [], [], [], []
        viewer.create_subscription(PoseWithCovarianceStamped, '/slam/pose', poses.append, 10)
        viewer.create_subscription(ConeDetections, '/slam/cone_map', maps.append, 10)
        viewer.create_subscription(Bool, '/slam/map_frozen', states.append, 10)
        viewer.create_subscription(Path, '/slam/path', paths.append, 10)
        viewer.create_subscription(MarkerArray, '/slam/markers', scenes.append, 10)
        viewer.create_subscription(Marker, '/slam/observations', scans.append, 10)
        speed.header.stamp.sec += 5
        speed.twist.twist.linear.x = 10.0
        slam.on_velocity(speed)
        slam.on_scan(ConeDetections(header=speed.header))
        assert not slam.reset_pending and slam.stamps[-1] == stamp
        deadline = time.monotonic() + 5
        while not all((maps, states, paths, scenes, scans)):
            assert time.monotonic() < deadline, 'Missing frozen snapshot'
            executor.spin_once(timeout_sec=0.05)
        assert states[-1].data and not poses
        assert len(maps[-1].cones) == 7
        assert timestamp(maps[-1].header) == stamp
        assert len(paths[-1].poses) == 22
        assert paths[-1].poses[-1].header == maps[-1].header
        assert all(m.header == maps[-1].header for m in scenes[-1].markers)
        assert scans[-1].action == Marker.DELETE

        slam.on_reset(Header(stamp=speed.header.stamp, frame_id='fsds/FSCar'))
        while states[-1].data:
            assert time.monotonic() < deadline, 'Reset did not clear the frozen state'
            executor.spin_once(timeout_sec=0.05)
        assert not slam.map_frozen and slam.frozen_timer is None
        assert slam.worker is not None and not slam.display_poses
    finally:
        executor.shutdown()
        viewer.destroy_node()
        slam.destroy_node()
        rclpy.try_shutdown()


def test_velocity_to_slam_over_ros():
    topics = ('imu', 'gps', 'gss', 'state_estimation/velocity', 'testing_only/track', 'testing_only/odom',
              'perception/sim/cones', 'slam/pose', 'slam/cone_map', 'slam/map_frozen',
              'slam/markers', 'slam/path', 'slam/observations', 'slam/origin', 'tf', 'slam/ground_truth',
              'perception/sim/reset')
    args = ['--ros-args', '-p', 'sensor_mode:=hardware', '-p', 'gaussian_noise_range_sigma:=0.0',
            '-p', 'gaussian_noise_bearing_sigma:=0.0']
    for topic in topics:
        args.extend(['-r', f'/{topic}:=/test_live_slam/{topic}'])
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    driver = rclpy.create_node('motion_test')
    estimator, detector, slam = VelocityEstimator(), SimulatedCones(), SlamNode()
    nodes = [driver, estimator, detector, slam]
    for node in nodes:
        executor.add_node(node)

    def wait_for(condition):
        deadline = time.monotonic() + 5
        while not condition():
            assert time.monotonic() < deadline, 'Timed out waiting for ROS messages'
            executor.spin_once(timeout_sec=0.05)

    try:
        poses, maps, frozen, velocities = [], [], [], []
        driver.create_subscription(PoseWithCovarianceStamped, '/slam/pose', poses.append, 10)
        driver.create_subscription(ConeDetections, '/slam/cone_map', maps.append, 10)
        driver.create_subscription(Bool, '/slam/map_frozen', frozen.append, 10)
        driver.create_subscription(TwistWithCovarianceStamped, '/state_estimation/velocity', velocities.append, 10)
        imu = driver.create_publisher(Imu, '/imu', 10)
        gss = driver.create_publisher(TwistWithCovarianceStamped, '/gss', 10)
        track = driver.create_publisher(Track, '/testing_only/track', 1)
        odom = driver.create_publisher(Odometry, '/testing_only/odom', 10)
        wait_for(lambda: all(p.get_subscription_count() for p in
                             [imu, gss, track, odom, detector.output, slam.map_pub, slam.pose_pub, slam.frozen_pub])
                 and estimator.output.get_subscription_count() == 2)
        assert {s.topic_name for s in slam.subscriptions} == {
            '/test_live_slam/state_estimation/velocity', '/test_live_slam/perception/sim/cones',
            '/test_live_slam/perception/sim/reset'}

        # Invalid samples and the old linear-only velocity message cannot initialize SLAM.
        bad = TwistWithCovarianceStamped()
        bad.header.stamp.sec = 1
        bad.header.frame_id = 'map'
        slam.on_velocity(bad)
        bad.header.frame_id = 'fsds/FSCar'
        bad.twist.covariance[35] = 1e6
        slam.on_velocity(bad)
        bad.twist.covariance[35] = 0.01
        bad.twist.twist.linear.x = math.nan
        slam.on_velocity(bad)
        assert not slam.motion.samples

        cone = Cone(color=Cone.YELLOW)
        cone.location.x, cone.location.y = 6.0, 1.0
        track.publish(Track(track=[cone]))
        wait_for(lambda: detector.track is not None)
        for i in range(4):
            t = i * 0.1
            yaw = 0.5 * t
            truth = Odometry(child_frame_id='fsds/FSCar')
            truth.header.stamp.sec = 1
            truth.header.stamp.nanosec = i * 100_000_000
            p = truth.pose.pose
            p.position.x, p.position.y = 10 * math.sin(yaw), 10 * (1 - math.cos(yaw))
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            odom.publish(truth)
            gyro = Imu()
            gyro.header.stamp = truth.header.stamp
            gyro.header.frame_id = truth.child_frame_id
            gyro.angular_velocity.z = 0.5
            gyro.linear_acceleration.y = 2.5
            speed = TwistWithCovarianceStamped(header=gyro.header)
            speed.twist.twist.linear.x = 5.0
            imu.publish(gyro)
            gss.publish(speed)
            wait_for(lambda: min(map(len, (poses, maps, frozen, velocities))) > i)
            assert timestamp(poses[-1].header) == timestamp(truth.header)
            assert maps[-1].header == poses[-1].header
            assert poses[-1].header.frame_id == 'slam_map'
            assert poses[-1].pose.pose.position.x == pytest.approx(p.position.x, abs=0.005)
            assert poses[-1].pose.pose.position.y == pytest.approx(p.position.y, abs=0.005)
            assert poses[-1].pose.pose.orientation.z == pytest.approx(p.orientation.z, abs=0.001)
            mapped, = maps[-1].cones
            assert mapped.location.x == pytest.approx(6.0, abs=0.005)
            assert mapped.color == Cone.YELLOW
            assert not frozen[-1].data
        assert 0 < poses[-1].pose.covariance[35] < 1.0
        assert velocities[-1].twist.twist.angular.z == pytest.approx(0.5, abs=0.001)
        assert 0 < velocities[-1].twist.covariance[35] < 0.01

        # A scan at the first fresh speed after a long gap starts an empty map exactly once.
        gyro.header.stamp.sec = 2
        speed.header.stamp = gyro.header.stamp
        slam.on_scan(ConeDetections(header=gyro.header))
        imu.publish(gyro)
        gss.publish(speed)
        wait_for(lambda: len(poses) == 5 and len(maps) == 5)
        assert poses[-1].pose.pose.position.x == 0
        assert not maps[-1].cones
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
