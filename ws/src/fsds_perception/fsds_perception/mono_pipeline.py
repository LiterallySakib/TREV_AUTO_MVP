import rclpy
from fsds_perception_msgs.msg import MonoCones
from rclpy.node import Node
from sensor_msgs.msg import Image

from fsds_perception.topics import MONO_CONES, MONO_IMAGE


class MonoPipeline(Node):
    def __init__(self):
        super().__init__('mono_pipeline')
        self._pub = self.create_publisher(MonoCones, MONO_CONES, 10)
        self.create_subscription(Image, MONO_IMAGE, self._on_image, 10)

    def _on_image(self, _msg: Image):
        # 1. YOLOv8 cone detection.
        # 2. RektNet keypoints.
        # 3. PnP.
        self._pub.publish(MonoCones())


def main(args=None):
    rclpy.init(args=args)
    node = MonoPipeline()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
