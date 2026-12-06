import rclpy
from fsds_perception_msgs.msg import ConeFiltered, LidarCones
from rclpy.node import Node

from fsds_perception.topics import LIDAR_CONE_FILTERED, LIDAR_CONES


class ConeReconstruction(Node):
    def __init__(self):
        super().__init__('cone_reconstruction')
        self._pub = self.create_publisher(LidarCones, LIDAR_CONES, 10)
        self.create_subscription(ConeFiltered, LIDAR_CONE_FILTERED, self._on_clusters, 10)

    def _on_clusters(self, _msg: ConeFiltered):
        # 1. Geometric filtering.
        # 2. Cone reconstruction.
        self._pub.publish(LidarCones())


def main(args=None):
    rclpy.init(args=args)
    node = ConeReconstruction()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
