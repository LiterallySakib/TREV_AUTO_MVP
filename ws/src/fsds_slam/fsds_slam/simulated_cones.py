"""FSDS testing-only track and pose to stamped, vehicle-relative detections."""
import math
from collections import deque
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fs_msgs.msg import Cone, Track
from fsds_perception_msgs.msg import ConeDetections
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
import yaml

from .cone_observation_model import ConeObservationModel
from .pose2d import Pose2D
from .visualization import cone_overlay


def planar_pose(pose):
    p, q = pose.position, pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, (p.x, p.y, norm))) or norm < 1e-9:
        return None
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return Pose2D(p.x, p.y, math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class SimulatedCones(Node):
    def __init__(self, **kwargs):
        super().__init__('simulated_cones', **kwargs)
        config = Path(get_package_share_directory('fsds_slam')) / 'config/slam.yaml'
        defaults = yaml.safe_load(config.read_text())['cone_observation']
        params = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        rate = params.pop('rate_hz')
        if not math.isfinite(rate) or not 0 < rate <= 1e9:
            raise ValueError('Invalid scan rate')
        self.period_ns = round(1e9 / rate)
        self.model = ConeObservationModel(**params, noise_seed=self.declare_parameter('noise_seed', -1).value)
        self.track = None
        self.next_scan_ns = None
        self.output = self.create_publisher(ConeDetections, '/perception/sim/cones', 10)
        # Only this simulator adapter sees truth. Align the comparison overlay
        # to the first velocity timestamp, independently of all estimated poses.
        self.poses = deque(maxlen=500)
        self.origin = None
        self.origin_pose = None
        self.reset_stamp = 0
        self.reset_pub = self.create_publisher(Header, '/perception/sim/reset', 10)
        self.truth_pub = self.create_publisher(Marker, '/slam/ground_truth', 1)
        self.create_subscription(Header, '/slam/origin', self.on_origin, 1)
        self.create_timer(1.0, self.publish_truth)
        self.create_subscription(Track, '/testing_only/track', self.on_track, 1)
        self.create_subscription(Odometry, '/testing_only/odom', self.on_odom, qos_profile_sensor_data)
        self.get_logger().info('Waiting for /testing_only/track. Start this node before the FSDS bridge.')

    def on_track(self, msg):
        self.track = [(c.location.x, c.location.y, c.color) for c in msg.track]
        self.next_scan_ns = None
        self.get_logger().info(f'Received track with {len(self.track)} cones')

    def on_origin(self, msg):
        if msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec < self.reset_stamp:
            return
        self.origin = msg
        self.origin_pose = None
        self.align_origin()

    def align_origin(self):
        if not self.origin or self.origin_pose or not self.poses:
            return
        stamp = self.origin.stamp.sec * 10**9 + self.origin.stamp.nanosec
        if self.poses[-1][0] >= stamp:
            nearest, pose = min(self.poses, key=lambda item: abs(item[0] - stamp))
            if abs(nearest - stamp) <= 50_000_000:
                self.origin_pose = pose

    def publish_truth(self):
        if not self.origin or not self.truth_pub.get_subscription_count():
            return
        cones = []
        if self.origin_pose and self.track:
            p = self.origin_pose
            c, s = math.cos(p.theta), math.sin(p.theta)
            cones = [(c * (x - p.x) + s * (y - p.y), c * (y - p.y) - s * (x - p.x), color)
                     for x, y, color in self.track]
        header = Header(frame_id=self.origin.frame_id, stamp=self.get_clock().now().to_msg())
        self.truth_pub.publish(cone_overlay(header, 'reference', (0, 0, 0), cones, 0.32, 0.16))

    def on_odom(self, msg):
        stamp = msg.header.stamp
        now = stamp.sec * 1_000_000_000 + stamp.nanosec
        pose = planar_pose(msg.pose.pose)
        if pose is None or not msg.child_frame_id:
            self.get_logger().warning('Invalid odometry pose or missing vehicle frame.', throttle_duration_sec=5.0)
            return
        if self.poses:
            previous_stamp, previous = self.poses[-1]
            elapsed = (now - previous_stamp) / 1e9
            if elapsed <= 0:
                return
            distance = math.hypot(pose.x - previous.x, pose.y - previous.y)
            turn = abs(math.remainder(pose.theta - previous.theta, math.tau))
            # Allow the supported driving speeds and some odometry tolerance.
            if distance > 0.3 + 80 * elapsed or turn > 0.2 + 10 * elapsed:
                self.get_logger().info('FSDS pose jumped. Starting a new mapping run.')
                self.reset_stamp = now
                self.reset_pub.publish(Header(stamp=stamp, frame_id=msg.child_frame_id))
                self.poses.clear()
                self.origin_pose = None
                self.publish_truth()
                self.origin = None
                self.next_scan_ns = None
        self.poses.append((now, pose))
        self.align_origin()
        if self.track is None:
            self.get_logger().warning('Missing track. Restart the bridge with competition_mode:=false.',
                                      throttle_duration_sec=10.0)
            return
        if self.next_scan_ns is not None and now < self.next_scan_ns:
            return

        # Use simulator time and skip missed intervals without emitting stale poses.
        if self.next_scan_ns is None:
            self.next_scan_ns = now
        self.next_scan_ns += (1 + (now - self.next_scan_ns) // self.period_ns) * self.period_ns
        result = ConeDetections()
        result.header.stamp = stamp
        result.header.frame_id = msg.child_frame_id
        for point, color in self.model.observe(self.track, pose):
            cone = Cone(color=color)
            cone.location.x, cone.location.y = point.x, point.y
            result.cones.append(cone)
        self.output.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedCones()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
