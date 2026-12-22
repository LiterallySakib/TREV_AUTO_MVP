"""FSDS testing-only track and pose to stamped, vehicle-relative detections."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fs_msgs.msg import Cone, Track
from fsds_perception_msgs.msg import ConeDetections
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import yaml

from .cone_observation_model import ConeObservationModel
from .pose2d import Pose2D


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
        self.create_subscription(Track, '/testing_only/track', self.on_track, 1)
        self.create_subscription(Odometry, '/testing_only/odom', self.on_odom, qos_profile_sensor_data)
        self.get_logger().info('Waiting for /testing_only/track. Start this node before the FSDS bridge.')

    def on_track(self, msg):
        self.track = [(c.location.x, c.location.y, c.color) for c in msg.track]
        self.next_scan_ns = None
        self.get_logger().info(f'Received track with {len(self.track)} cones')

    def on_odom(self, msg):
        if self.track is None:
            self.get_logger().warning('Missing track. Restart the bridge with competition_mode:=false.',
                                      throttle_duration_sec=10.0)
            return
        stamp = msg.header.stamp
        now = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.next_scan_ns is not None and now < self.next_scan_ns:
            return
        pose = planar_pose(msg.pose.pose)
        if pose is None or not msg.child_frame_id:
            self.get_logger().warning('Invalid odometry pose or missing vehicle frame.', throttle_duration_sec=5.0)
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
