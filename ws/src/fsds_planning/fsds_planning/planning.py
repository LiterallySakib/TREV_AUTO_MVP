import rclpy
from fs_msgs.msg import ControlCommand
from fsds_perception.topics import (
    LIDAR_CONE_FILTERED,
    LIDAR_CONES,
    LIDAR_GROUND_FILTERED,
    MONO_CONES,
    STEREO_CONES,
)
from fsds_perception_msgs.msg import (
    ConeFiltered,
    GroundFiltered,
    LidarCones,
    MonoCones,
    StereoCones,
)
from rclpy.node import Node

CONTROL_COMMAND = '/control_command'


class Planning(Node):
    def __init__(self):
        super().__init__('planning')
        self._control_pub = self.create_publisher(ControlCommand, CONTROL_COMMAND, 1)
        self.create_subscription(GroundFiltered, LIDAR_GROUND_FILTERED, self._on_ground_filtered, 10)
        self.create_subscription(ConeFiltered, LIDAR_CONE_FILTERED, self._on_cone_filtered, 10)
        self.create_subscription(LidarCones, LIDAR_CONES, self._on_lidar_cones, 10)
        self.create_subscription(MonoCones, MONO_CONES, self._on_mono_cones, 10)
        self.create_subscription(StereoCones, STEREO_CONES, self._on_stereo_cones, 10)

    def _on_ground_filtered(self, _msg: GroundFiltered):
        pass

    def _on_cone_filtered(self, _msg: ConeFiltered):
        pass

    def _on_lidar_cones(self, _msg: LidarCones):
        pass

    def _on_mono_cones(self, _msg: MonoCones):
        pass

    def _on_stereo_cones(self, _msg: StereoCones):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = Planning()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
