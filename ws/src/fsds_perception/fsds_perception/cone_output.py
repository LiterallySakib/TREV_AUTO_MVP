import rclpy
from fs_msgs.msg import ControlCommand
from fsds_perception_msgs.msg import EkfCones
from rclpy.node import Node

from fsds_perception.topics import CONTROL_COMMAND, EKF_CONES


class ConeOutput(Node):
    """3D cone coordinates relative to the car, plus color.

    /control_command is advertised here so planning can publish it later.
    """

    def __init__(self):
        super().__init__('cone_output')
        self._control_pub = self.create_publisher(ControlCommand, CONTROL_COMMAND, 1)
        self.create_subscription(EkfCones, EKF_CONES, self._on_cones, 10)

    def _on_cones(self, _msg: EkfCones):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = ConeOutput()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
