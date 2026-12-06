import rclpy
from fsds_perception_msgs.msg import StereoCones
from rclpy.node import Node
from sensor_msgs.msg import Image

from fsds_perception.topics import STEREO_CONES, STEREO_LEFT, STEREO_RIGHT


class StereoPipeline(Node):
    def __init__(self):
        super().__init__('stereo_pipeline')
        self._left = False
        self._right = False
        self._pub = self.create_publisher(StereoCones, STEREO_CONES, 10)
        self.create_subscription(Image, STEREO_LEFT, self._on_left, 10)
        self.create_subscription(Image, STEREO_RIGHT, self._on_right, 10)

    def _on_left(self, _msg: Image):
        self._left = True
        self._try_publish()

    def _on_right(self, _msg: Image):
        self._right = True
        self._try_publish()

    def _try_publish(self):
        if not (self._left and self._right):
            return
        self._left = False
        self._right = False
        # SIFT and ZED SDK depth.
        self._pub.publish(StereoCones())


def main(args=None):
    rclpy.init(args=args)
    node = StereoPipeline()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
