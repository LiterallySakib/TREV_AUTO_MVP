import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from fsds_perception.topics import LIDAR_CONE_FILTERED, LIDAR_GROUND_FILTERED


class ConeFiltering(Node):
    def __init__(self):
        super().__init__('cone_filtering')
        self._pub = self.create_publisher(Empty, LIDAR_CONE_FILTERED, 10)
        self.create_subscription(Empty, LIDAR_GROUND_FILTERED, self._on_cloud, 10)

    def _on_cloud(self, _msg: Empty):
        # DBSCAN cone clustering.
        self._pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = ConeFiltering()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
