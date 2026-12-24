import rclpy
from fsds_perception_msgs.msg import LidarCones
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from fsds_perception.topics import LIDAR1_POINTS, LIDAR2_POINTS, LIDAR_CONES


class LidarPipeline(Node):
    def __init__(self):
        super().__init__('lidar_pipeline')
        self._lidar1 = None
        self._lidar2 = None
        self._pub = self.create_publisher(LidarCones, LIDAR_CONES, 10)
        self.create_subscription(PointCloud2, LIDAR1_POINTS, self._on_lidar1, 10)
        self.create_subscription(PointCloud2, LIDAR2_POINTS, self._on_lidar2, 10)

    def _on_lidar1(self, msg: PointCloud2):
        self._lidar1 = msg
        self._try_publish()

    def _on_lidar2(self, msg: PointCloud2):
        self._lidar2 = msg
        self._try_publish()

    def _try_publish(self):
        if self._lidar1 is None or self._lidar2 is None:
            return
        # 1. Ground filtering, RANSAC.
        # 2. Cone filtering, DBSCAN.
        # 3. Geometric filtering, then cone reconstruction.
        self._pub.publish(LidarCones())


def main(args=None):
    rclpy.init(args=args)
    node = LidarPipeline()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
