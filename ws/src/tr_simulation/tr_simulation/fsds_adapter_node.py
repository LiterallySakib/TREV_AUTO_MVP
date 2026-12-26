from copy import deepcopy
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from tf2_ros import StaticTransformBroadcaster

from tr_simulation.gps_noise_model import GPSNoiseModel, GPS_PROFILES
from tr_simulation.gps_noise_model import native_position_covariance, offset_position
from tr_simulation.gss_noise_model import GSSNoiseModel
from tr_simulation.imu_noise_model import IMUNoiseModel
from tr_simulation.sensor_mount import AttitudeHistory, SensorMount, add, conjugate
from tr_simulation.sensor_mount import lever_acceleration, normalize, rotate, rotate_covariance
from tr_simulation.sensor_timing import SensorStream, stamp_ns


class FSDSAdapterNode(Node):

    def __init__(self):
        super().__init__('fsds_adapter_node')

        self.gps_noise_enabled = self.declare_parameter('gps_noise.enabled', True).value
        profile = self.declare_parameter('gps_noise.profile', 'standalone').value
        profiles = {}
        for name, defaults in GPS_PROFILES.items():
            profiles[name] = {
                key: self.declare_parameter(
                    f'gps_noise.{name}.{key + "_std_m" if key != "correlation_time_s" else key}',
                    value).value
                for key, value in defaults.items()
            }
        if profile not in profiles:
            raise ValueError(f'Unknown GPS profile {profile!r}; choose standalone or rtk')
        self.gps_noise = GPSNoiseModel(**profiles[profile],
                                      seed=self.declare_parameter('gps_noise.seed', -1).value)
        self.imu_noise = IMUNoiseModel(
            accel_startup_std=self.declare_parameter(
                'imu_noise.accel_startup_std_m_s2', 0.05).value,
            gyro_startup_std=self.declare_parameter(
                'imu_noise.gyro_startup_std_rad_s', 0.005).value,
            native_bias_prior_s=self.declare_parameter(
                'imu_noise.native_bias_prior_s', 0.0).value,
            seed=self.declare_parameter('imu_noise.seed', -1).value,
        )
        self.imu_stream = SensorStream(self.declare_parameter('timing.imu_latency_s', 0.005).value)
        self.gps_stream = SensorStream(self.declare_parameter('timing.gps_latency_s', 0.1).value)
        self.gss_stream = SensorStream(self.declare_parameter('timing.gss_latency_s', 0.01).value)
        self.gss_noise = GSSNoiseModel(
            white_std=self.declare_parameter('gss_noise.white_std_m_s', 0.32).value,
            scale_std=self.declare_parameter('gss_noise.scale_std', 0.005).value,
            seed=self.declare_parameter('gss_noise.seed', -1).value,
        )
        self.attitude = AttitudeHistory()
        self.imu_mount = self.load_mount('imu')
        self.gps_mount = self.load_mount('gps')
        self.gss_mount = self.load_mount('gss')
        mounts = (self.imu_mount, self.gps_mount, self.gss_mount)
        parent = self.declare_parameter('mounts.parent_frame', 'fsds/FSCar').value
        if not parent or len({parent, *(m.frame for m in mounts)}) != len(mounts) + 1:
            raise ValueError('Sensor frames must be distinct from each other and the parent')
        self.static_tf = StaticTransformBroadcaster(self)
        transforms = []
        for mount in mounts:
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.child_frame_id = mount.frame
            tx, ty, tz = mount.position
            transform.transform.translation.x = tx
            transform.transform.translation.y = ty
            transform.transform.translation.z = tz
            qx, qy, qz, qw = mount.rotation
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            transforms.append(transform)
        self.static_tf.sendTransform(transforms)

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
        # Latency is simulated from arrival time, independently of /clock.
        # A steady timer also releases messages when no new samples arrive.
        self.delay_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.delay_timer = self.create_timer(0.002, self.flush_delayed, clock=self.delay_clock)

    def load_mount(self, sensor):
        """Read the fixed mounting position and orientation for one sensor."""
        prefix = 'mounts.' + sensor
        return SensorMount(
            self.declare_parameter(prefix + '.frame', sensor + '_link').value,
            self.declare_parameter(prefix + '.position_m', [0., 0., 0.]).value,
            self.declare_parameter(prefix + '.rpy_deg', [0., 0., 0.]).value,
        )

    def flush_delayed(self):
        """Release any pending sensor messages whose simulated delay has elapsed."""
        now = time.monotonic_ns()
        for stream, publisher in ((self.imu_stream, self.imu_publisher),
                                  (self.gps_stream, self.gps_publisher),
                                  (self.gss_stream, self.gss_publisher)):
            for msg in stream.ready(now):
                publisher.publish(msg)

    def imu_callback(self, msg):
        arrival_ns = time.monotonic_ns()
        # FSDS v2.2.0 subtracts +g in its ENU world frame instead of -g.
        # Add 2g along world-up, expressed in the original IMU body frame.
        orientation = msg.orientation
        try:
            q = normalize((orientation.x, orientation.y, orientation.z, orientation.w))
        except ValueError:
            self.get_logger().warning('Ignoring IMU sample with invalid orientation',
                                      throttle_duration_sec=5.0)
            return
        stamp = stamp_ns(msg)
        if not self.imu_stream.accept(stamp):
            return
        self.attitude.observe(stamp, q)
        imu_msg = deepcopy(msg)
        accel = imu_msg.linear_acceleration
        correction = add(rotate(conjugate(q), (0., 0., 2.0 * 9.80665)),
                         lever_acceleration(self.imu_mount.position,
                                            self.attitude.omega, self.attitude.alpha))
        accel.x, accel.y, accel.z = add((accel.x, accel.y, accel.z), correction)
        self.imu_noise.apply(imu_msg)
        # The output vectors and covariance are expressed in the mounted sensor frame.
        for field in ('linear_acceleration', 'angular_velocity'):
            vector = getattr(imu_msg, field)
            vector.x, vector.y, vector.z = self.imu_mount.body_to_sensor(
                (vector.x, vector.y, vector.z))
            cov_field = field + '_covariance'
            setattr(imu_msg, cov_field, rotate_covariance(getattr(imu_msg, cov_field),
                                                         conjugate(self.imu_mount.rotation)))
        imu_msg.header.frame_id = self.imu_mount.frame

        # A raw six-axis IMU does not measure absolute orientation. FSDS
        # supplies the true orientation, so do not expose it to autonomy.
        imu_msg.orientation.x = 0.0
        imu_msg.orientation.y = 0.0
        imu_msg.orientation.z = 0.0
        imu_msg.orientation.w = 1.0
        imu_msg.orientation_covariance = [-1.0] + [0.0] * 8
        for ready in self.imu_stream.enqueue(imu_msg, arrival_ns):
            self.imu_publisher.publish(ready)

    def gps_callback(self, msg):
        arrival_ns = time.monotonic_ns()
        stamp = stamp_ns(msg)
        if not self.gps_stream.accept(stamp):
            return
        noisy_msg = deepcopy(msg)
        noisy_msg.header.frame_id = self.gps_mount.frame
        if (msg.status.status >= NavSatStatus.STATUS_FIX and -90.0 < msg.latitude < 90.0
                and -180.0 <= msg.longitude <= 180.0 and math.isfinite(msg.altitude)):
            offset = (0., 0., 0.)
            if any(self.gps_mount.position):
                attitude = self.attitude.nearest(stamp)
                if attitude is None:
                    self.get_logger().warning('GPS lever arm requires a recent raw IMU attitude',
                                              throttle_duration_sec=5.0)
                    return
                offset = rotate(attitude, self.gps_mount.position)
            if self.gps_noise_enabled:
                error = self.gps_noise.sample(stamp)
                if error is None:
                    return
                offset = add(offset, error)
                noisy_msg.position_covariance = self.gps_noise.position_covariance(
                    msg.position_covariance)
            else:
                noisy_msg.position_covariance = native_position_covariance(msg.position_covariance)
            noisy_msg.latitude, noisy_msg.longitude, noisy_msg.altitude = offset_position(
                msg.latitude, msg.longitude, msg.altitude, *offset)
            noisy_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        for ready in self.gps_stream.enqueue(noisy_msg, arrival_ns):
            self.gps_publisher.publish(ready)

    def gss_callback(self, msg):
        """Simulate one planar speed measurement per unique FSDS sample."""
        arrival_ns = time.monotonic_ns()
        stamp = stamp_ns(msg)
        if not self.gss_stream.accept(stamp):
            return
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        measured, covariance = self.gss_noise.sample(
            stamp, self.gss_mount, (v.x, v.y, v.z), (w.x, w.y, w.z))
        output = TwistWithCovarianceStamped()
        output.header.stamp = deepcopy(msg.header.stamp)
        output.header.frame_id = self.gss_mount.frame
        output.twist.twist.linear.x, output.twist.twist.linear.y = measured
        output.twist.covariance = covariance
        for ready in self.gss_stream.enqueue(output, arrival_ns):
            self.gss_publisher.publish(ready)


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
