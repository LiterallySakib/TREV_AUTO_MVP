import rclpy
from fsds_perception_msgs.msg import ConeFiltered, GroundFiltered
from rclpy.node import Node

from fsds_perception.topics import LIDAR_CONE_FILTERED, LIDAR_GROUND_FILTERED


class ConeFiltering(Node):
    def __init__(self):
        super().__init__('cone_filtering')
        self._pub = self.create_publisher(ConeFiltered, LIDAR_CONE_FILTERED, 10)
        self.create_subscription(GroundFiltered, LIDAR_GROUND_FILTERED, self._on_cloud, 10)

    def _on_cloud(self, _msg: GroundFiltered):
        # DBSCAN cone clustering.
        self._pub.publish(ConeFiltered())


def main(args=None):
    rclpy.init(args=args)
    node = ConeFiltering()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
