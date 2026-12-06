import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from fsds_perception.topics import EKF_CONES, LIDAR_CONES, MONO_CONES, STEREO_CONES


class EkfSlam(Node):
    def __init__(self):
        super().__init__('ekf_slam')
        self._pub = self.create_publisher(Empty, EKF_CONES, 10)
        self.create_subscription(Empty, LIDAR_CONES, self._on_observation, 10)
        self.create_subscription(Empty, MONO_CONES, self._on_observation, 10)
        self.create_subscription(Empty, STEREO_CONES, self._on_observation, 10)

    def _on_observation(self, _msg: Empty):
        # Late fusion of the three cone pipelines.
        self._pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = EkfSlam()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
