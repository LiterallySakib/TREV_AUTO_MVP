"""Connect stamped EKF twists and vehicle-frame cone detections to graph SLAM."""
import json
import math
import os
from pathlib import Path
import socket
import subprocess

from ament_index_python.packages import get_package_share_directory
from fs_msgs.msg import Cone
from fsds_perception_msgs.msg import ConeDetections
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

from .odometry import MotionBuffer, Twist


class GraphWorker:
    """Keep GTSAM and its NumPy ABI separate from Humble's rclpy interpreter."""

    def __init__(self):
        config = Path(get_package_share_directory('fsds_slam')) / 'config/slam.yaml'
        package = Path(__file__).resolve().parents[1]
        parent, child = socket.socketpair()
        with child, parent:
            parent.settimeout(10)
            self.process = subprocess.Popen(
                ['/opt/cone-slam/bin/python', '-P', '-m', 'fsds_slam.graph_worker', str(config)],
                stdin=child, stdout=child, env=dict(os.environ, PYTHONPATH=str(package)),
            )
            self.stream = parent.makefile('rw', encoding='utf-8')
        try:
            if self.stream.readline().strip() != 'ready':
                raise RuntimeError('GTSAM failed to start. Check the cone-slam environment.')
        except BaseException:
            self.close()
            raise

    def update(self, dt, delta, variances, cones, reset):
        request = json.dumps([dt, delta, variances, cones, reset], allow_nan=False)
        self.stream.write(request + '\n')
        self.stream.flush()
        result = self.stream.readline()
        if not result:
            raise RuntimeError('GTSAM worker exited before publishing the pose')
        return json.loads(result)

    def close(self):
        self.stream.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()


def timestamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class SlamNode(Node):
    def __init__(self, **kwargs):
        super().__init__('slam', **kwargs)
        self.body_frame = self.declare_parameter('body_frame', 'fsds/FSCar').value
        self.map_frame = self.declare_parameter('map_frame', 'slam_map').value
        timeout = self.declare_parameter('velocity_timeout_s', 0.2).value
        if not self.body_frame or not self.map_frame or self.body_frame == self.map_frame:
            raise ValueError('The vehicle and map frames must be named and distinct')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('velocity_timeout_s must be finite and positive')
        self.motion = MotionBuffer(round(timeout * 1e9))
        self.reset_pending = False
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/slam/pose', 10)
        self.map_pub = self.create_publisher(ConeDetections, '/slam/cone_map', 1)
        self.frozen_pub = self.create_publisher(Bool, '/slam/map_frozen', 1)
        self.create_subscription(TwistWithCovarianceStamped, '/state_estimation/velocity', self.on_velocity, 100)
        self.create_subscription(ConeDetections, '/perception/sim/cones', self.on_scan, 10)
        self.worker = GraphWorker()
        self.get_logger().info(f'Waiting for stamped body velocity in {self.body_frame}')

    def valid_header(self, header):
        if timestamp(header) <= 0 or header.frame_id != self.body_frame:
            self.get_logger().warning(f'Expected a positive timestamp and frame {self.body_frame!r}',
                                      throttle_duration_sec=5.0)
            return False
        return True

    def on_velocity(self, msg):
        if not self.valid_header(msg.header):
            return
        twist = msg.twist.twist
        variance = tuple(float(msg.twist.covariance[i]) for i in (0, 7, 35))
        if not (math.hypot(twist.linear.x, twist.linear.y) <= 80 and abs(twist.angular.z) <= 10
                and all(0 <= v < 1e6 for v in variance)):
            self.get_logger().warning('Invalid body velocity or unavailable yaw rate. Rebuild the velocity node.',
                                      throttle_duration_sec=5.0)
            return
        stamp = timestamp(msg.header)
        gap = self.motion.add_twist(Twist(stamp, twist.linear.x, twist.linear.y, twist.angular.z, variance))
        if gap:
            self.get_logger().warning('Velocity gap. Starting a new SLAM map at the current vehicle pose.')
            self.reset_pending = True
        self.process_ready()

    def on_scan(self, msg):
        if not self.valid_header(msg.header):
            return
        cones = [(c.location.x, c.location.y, c.color) for c in msg.cones
                 if 0 < math.hypot(c.location.x, c.location.y) < math.inf]
        self.motion.add_scan(timestamp(msg.header), cones)
        self.process_ready()

    def process_ready(self):
        for stamp, dt, delta, variances, cones in self.motion.ready():
            self.publish(stamp, self.worker.update(dt, delta, variances, cones, self.reset_pending))
            self.reset_pending = False

    def publish(self, stamp, result):
        (x, y, yaw), covariance, landmarks, frozen = result
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        for axis in (2, 3, 4):
            msg.pose.covariance[7 * axis] = 1e6
        for i, row in enumerate((0, 1, 5)):
            for j, col in enumerate((0, 1, 5)):
                msg.pose.covariance[6 * row + col] = covariance[i][j]
        self.pose_pub.publish(msg)
        cone_map = ConeDetections(header=msg.header)
        for x, y, color in landmarks:
            cone = Cone(color=color)
            cone.location.x, cone.location.y = x, y
            cone_map.cones.append(cone)
        self.map_pub.publish(cone_map)
        self.frozen_pub.publish(Bool(data=frozen))

    def destroy_node(self):
        self.worker.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SlamNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
