import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class FSDSAdapterNode(Node):

    def __init__(self):
        super().__init__('fsds_adapter_node')

        self.imu_publisher = self.create_publisher(
            Imu,
            '/sensors/imu',
            qos_profile_sensor_data
        )

        self.imu_subscription = self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            qos_profile_sensor_data
        )

    def imu_callback(self, msg):
        self.imu_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = FSDSAdapterNode()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()