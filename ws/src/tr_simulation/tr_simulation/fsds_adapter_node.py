import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu, NavSatFix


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

        self.gps_publisher = self.create_publisher(
            NavSatFix,
            '/sensors/gps',
            qos_profile_sensor_data
        )

        self.gps_subscription = self.create_subscription(
            NavSatFix,
            '/gps',
            self.gps_callback,
            qos_profile_sensor_data
        )

        self.gss_publisher = self.create_publisher(
            TwistWithCovarianceStamped,
            '/sensors/ground_speed',
            qos_profile_sensor_data
        )

        self.gss_subscription = self.create_subscription(
            TwistWithCovarianceStamped,
            '/gss',
            self.gss_callback,
            qos_profile_sensor_data
        )

    def imu_callback(self, msg):
        self.imu_publisher.publish(msg)

    def gps_callback(self, msg):
        self.gps_publisher.publish(msg)

    def gss_callback(self, msg):
        self.gss_publisher.publish(msg)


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
