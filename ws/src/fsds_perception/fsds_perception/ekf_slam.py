import rclpy
from fsds_perception_msgs.msg import EkfCones, LidarCones, MonoCones, StereoCones
from rclpy.node import Node

from fsds_perception.topics import EKF_CONES, LIDAR_CONES, MONO_CONES, STEREO_CONES


class EkfSlam(Node):
    def __init__(self):
        super().__init__('ekf_slam')
        self._pub = self.create_publisher(EkfCones, EKF_CONES, 10)
        self.create_subscription(LidarCones, LIDAR_CONES, self._on_observation, 10)
        self.create_subscription(MonoCones, MONO_CONES, self._on_observation, 10)
        self.create_subscription(StereoCones, STEREO_CONES, self._on_observation, 10)

    def _on_observation(self, _msg: LidarCones | MonoCones | StereoCones):
        # Late fusion of the three cone pipelines.
        self._pub.publish(EkfCones())


def main(args=None):
    rclpy.init(args=args)
    node = EkfSlam()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
