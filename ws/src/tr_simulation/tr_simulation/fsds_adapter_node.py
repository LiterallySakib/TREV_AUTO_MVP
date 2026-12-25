from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

from tr_simulation.gps_noise_model import GPSNoiseModel, offset_position


class FSDSAdapterNode(Node):

    def __init__(self):
        super().__init__('fsds_adapter_node')

        self.gps_noise_enabled = self.declare_parameter('gps_noise.enabled', True).value
        self.gps_noise = GPSNoiseModel(
            white_xy=self.declare_parameter('gps_noise.white_xy_std_m', 0.6).value,
            bias_xy=self.declare_parameter('gps_noise.bias_xy_std_m', 0.8).value,
            white_z=self.declare_parameter('gps_noise.white_z_std_m', 1.2).value,
            bias_z=self.declare_parameter('gps_noise.bias_z_std_m', 1.6).value,
            correlation_time_s=self.declare_parameter('gps_noise.correlation_time_s', 30.0).value,
            seed=self.declare_parameter('gps_noise.seed', -1).value,
        )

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
        if (not self.gps_noise_enabled or msg.status.status < NavSatStatus.STATUS_FIX
                or not -90.0 < msg.latitude < 90.0
                or not -180.0 <= msg.longitude <= 180.0):
            self.gps_publisher.publish(msg)
            return

        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        error = self.gps_noise.sample(stamp_ns)
        if error is None:
            return  # Do not generate new noise for a repeated GPS fix.

        noisy_msg = deepcopy(msg)
        noisy_msg.latitude, noisy_msg.longitude, noisy_msg.altitude = offset_position(
            msg.latitude, msg.longitude, msg.altitude, *error
        )
        noisy_msg.position_covariance = self.gps_noise.position_covariance(
            msg.position_covariance
        )
        noisy_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.gps_publisher.publish(noisy_msg)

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
