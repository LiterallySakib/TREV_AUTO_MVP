import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty

from fsds_perception.topics import LIDAR_GROUND_FILTERED, LIDAR_POINTS


class GroundFiltering(Node):
    def __init__(self):
        super().__init__('ground_filtering')
        self._pub = self.create_publisher(Empty, LIDAR_GROUND_FILTERED, 10)
        self.create_subscription(PointCloud2, LIDAR_POINTS, self._on_cloud, 10)

    def _on_cloud(self, _msg: PointCloud2):
        # RANSAC ground removal.
        self._pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = GroundFiltering()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
