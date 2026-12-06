import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from fsds_perception.topics import LIDAR_CONE_FILTERED, LIDAR_CONES


class ConeReconstruction(Node):
    def __init__(self):
        super().__init__('cone_reconstruction')
        self._pub = self.create_publisher(Empty, LIDAR_CONES, 10)
        self.create_subscription(Empty, LIDAR_CONE_FILTERED, self._on_clusters, 10)

    def _on_clusters(self, _msg: Empty):
        # 1. Geometric filtering.
        # 2. Cone reconstruction.
        self._pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = ConeReconstruction()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
