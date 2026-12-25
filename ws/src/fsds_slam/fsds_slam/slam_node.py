"""Connect stamped EKF twists and vehicle-frame cone detections to graph SLAM."""
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import time
from collections import deque

from ament_index_python.packages import get_package_share_directory
from fs_msgs.msg import Cone
from fsds_perception_msgs.msg import ConeDetections
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .odometry import MAX_TRAIL_POSES, MotionBuffer, Twist
from .visualization import cone_markers, path_message, scan_marker, vehicle_marker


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

    def update(self, dt, delta, variances, cones, reset, history=0):
        request = json.dumps([dt, delta, variances, cones, reset, history], allow_nan=False)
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
        self.reset_stamp = 0
        self.frozen_timer = None
        self.map_frozen = False
        self.display_poses = deque(maxlen=2)
        self.display_stamp = 0
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/slam/pose', 10)
        self.map_pub = self.create_publisher(ConeDetections, '/slam/cone_map', 1)
        self.frozen_pub = self.create_publisher(Bool, '/slam/map_frozen', 1)
        self.markers = self.create_publisher(MarkerArray, '/slam/markers', 10)
        self.path_pub = self.create_publisher(RosPath, '/slam/path', 1)
        self.scan_pub = self.create_publisher(Marker, '/slam/observations', 1)
        self.origin_pub = self.create_publisher(Header, '/slam/origin', 1)
        self.tf = TransformBroadcaster(self)
        self.stamps = deque(maxlen=MAX_TRAIL_POSES)
        self.create_subscription(TwistWithCovarianceStamped, '/state_estimation/velocity', self.on_velocity, 100)
        self.create_subscription(ConeDetections, '/perception/sim/cones', self.on_scan, 10)
        self.create_subscription(Header, '/perception/sim/reset', self.on_reset, 10)
        self.worker = GraphWorker()
        self.create_timer(1 / 60, self.publish_display_pose)
        self.get_logger().info(f'Waiting for stamped body velocity in {self.body_frame}')

    def valid_header(self, header):
        if timestamp(header) <= 0 or header.frame_id != self.body_frame:
            self.get_logger().warning(f'Expected a positive timestamp and frame {self.body_frame!r}',
                                      throttle_duration_sec=5.0)
            return False
        return True

    def on_velocity(self, msg):
        if self.map_frozen or not self.valid_header(msg.header) or timestamp(msg.header) < self.reset_stamp:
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
        if gap or not self.stamps:
            self.stamps.clear()
            self.stamps.append(stamp)
            self.origin_pub.publish(Header(stamp=msg.header.stamp, frame_id=self.map_frame))
        if gap:
            self.get_logger().warning('Velocity gap. Starting a new SLAM map at the current vehicle pose.')
            self.reset_pending = True
            self.display_poses.clear()
        self.process_ready()

    def on_scan(self, msg):
        if self.map_frozen or not self.valid_header(msg.header) or timestamp(msg.header) < self.reset_stamp:
            return
        cones = [(c.location.x, c.location.y, c.color) for c in msg.cones
                 if 0 < math.hypot(c.location.x, c.location.y) < math.inf]
        self.motion.add_scan(timestamp(msg.header), cones)
        self.process_ready()

    def on_reset(self, msg):
        stamp = timestamp(msg)
        if not self.valid_header(msg) or stamp <= self.reset_stamp:
            return
        self.reset_stamp = stamp
        if self.frozen_timer is not None:
            self.destroy_timer(self.frozen_timer)
            self.frozen_timer = None
        self.map_frozen = False
        self.reset_pending = True
        self.motion = MotionBuffer(self.motion.timeout_ns)
        self.stamps.clear()
        self.display_poses.clear()
        header = Header(stamp=msg.stamp, frame_id=self.map_frame)
        self.markers.publish(MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)]))
        self.scan_pub.publish(scan_marker(header, (0, 0, 0), None))
        self.path_pub.publish(RosPath(header=header))
        self.map_pub.publish(ConeDetections(header=header))
        self.frozen_pub.publish(Bool(data=False))
        if self.worker is None:
            self.worker = GraphWorker()

    def process_ready(self):
        for stamp, dt, delta, variances, cones in self.motion.ready():
            if dt > 0:
                self.stamps.append(stamp)
            history = len(self.stamps) if self.path_pub.get_subscription_count() else 0
            result = self.worker.update(dt, delta, variances, cones, self.reset_pending, history)
            self.publish(stamp, result, cones)
            self.reset_pending = False
            if self.map_frozen:
                self.worker.close()
                self.worker = None
                break

    def publish_display_pose(self):
        if not self.display_poses:
            return
        stamp, (x, y, yaw), received = self.display_poses[-1]
        if len(self.display_poses) == 2:
            previous_stamp, (px, py, previous_yaw), _ = self.display_poses[0]
            interval = stamp - previous_stamp
            elapsed = min(time.monotonic_ns() - received, interval)
            fraction = elapsed / interval
            stamp = previous_stamp + elapsed
            x = px + (x - px) * fraction
            y = py + (y - py) * fraction
            yaw = previous_yaw + math.remainder(yaw - previous_yaw, math.tau) * fraction
        if stamp <= self.display_stamp:
            return
        self.display_stamp = stamp
        header = Header(frame_id=self.map_frame)
        header.stamp.sec, header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        transform = TransformStamped(header=header, child_frame_id='slam_vehicle')
        transform.transform.translation.x, transform.transform.translation.y = x, y
        rotation = transform.transform.rotation
        rotation.z, rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(transform)
        if self.markers.get_subscription_count():
            self.markers.publish(MarkerArray(markers=[vehicle_marker(header, x, y, rotation)]))

    def publish(self, stamp, result, cones):
        (x, y, yaw), covariance, landmarks, frozen, trail = result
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
        transform = TransformStamped(header=msg.header, child_frame_id='slam_vehicle')
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation = msg.pose.pose.orientation
        markers = path = scan = None
        if frozen or self.markers.get_subscription_count():
            markers = cone_markers(msg.header, landmarks)
            if frozen:
                markers.markers.append(vehicle_marker(msg.header, x, y, transform.transform.rotation))
        if trail and (frozen or self.path_pub.get_subscription_count()):
            path = path_message(msg.header, self.stamps, trail)
        if frozen or self.scan_pub.get_subscription_count():
            scan = scan_marker(msg.header, (x, y, yaw), None if frozen else cones)
        cone_map = ConeDetections(header=msg.header)
        for x, y, color in landmarks:
            cone = Cone(color=color)
            cone.location.x, cone.location.y = x, y
            cone_map.cones.append(cone)

        def publish_snapshot():
            if frozen:
                self.tf.sendTransform(transform)
            if markers is not None:
                self.markers.publish(markers)
            if path is not None:
                self.path_pub.publish(path)
            if scan is not None:
                self.scan_pub.publish(scan)
            self.map_pub.publish(cone_map)
            self.frozen_pub.publish(Bool(data=frozen))

        publish_snapshot()
        if frozen:
            self.map_frozen = True
            self.display_poses.clear()
            # Late viewers get the original closure stamps. Live /slam/pose ends here.
            self.frozen_timer = self.create_timer(1.0, publish_snapshot)
            self.get_logger().info('Loop closed. Map and trajectory frozen until the next simulator reset.')
        elif not self.display_poses or stamp > self.display_poses[-1][0]:
            self.display_poses.append((stamp, (x, y, yaw), time.monotonic_ns()))

    def destroy_node(self):
        if self.worker is not None:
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
