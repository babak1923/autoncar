#!/usr/bin/env python3
"""Publishes sensor_msgs/Imu from an MPU6050 polled over I2C."""
from autoncar_base.mpu6050_driver import MPU6050
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

# Orientation is not observable from a 6-DoF IMU (no magnetometer), so it is
# left at the sensor_msgs/Imu "unknown" convention.
ORIENTATION_UNKNOWN_COV = [-1.0] + [0.0] * 8


class MPU6050Node(Node):

    def __init__(self):
        super().__init__('mpu6050')

        self.declare_parameter('bus_num', 7)
        self.declare_parameter('address', 0x68)
        self.declare_parameter('accel_fs_g', 2)
        self.declare_parameter('gyro_fs_dps', 250)
        self.declare_parameter('dlpf_cfg', 3)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 100.0)
        self.declare_parameter('linear_acceleration_stddev', 0.0)
        self.declare_parameter('angular_velocity_stddev', 0.0)
        # Constant offsets subtracted at publish time -- fill in from
        # calibrate_mpu6050 (run it with the sensor flat and stationary).
        # Gyro bias should be ~0 on a healthy sensor; accel bias is
        # measured with gravity already removed on whichever axis reads
        # ~+9.80665 m/s^2 flat, so don't zero that axis out.
        self.declare_parameter('linear_acceleration_bias', [0.0, 0.0, 0.0])
        self.declare_parameter('angular_velocity_bias', [0.0, 0.0, 0.0])

        self.frame_id = self.get_parameter('frame_id').value
        rate_hz = self.get_parameter('rate_hz').value
        accel_var = self.get_parameter('linear_acceleration_stddev').value ** 2
        gyro_var = self.get_parameter('angular_velocity_stddev').value ** 2
        self.accel_covariance = [accel_var, 0.0, 0.0, 0.0, accel_var, 0.0, 0.0, 0.0, accel_var]
        self.gyro_covariance = [gyro_var, 0.0, 0.0, 0.0, gyro_var, 0.0, 0.0, 0.0, gyro_var]
        self.accel_bias = self.get_parameter('linear_acceleration_bias').value
        self.gyro_bias = self.get_parameter('angular_velocity_bias').value

        # bus_num/address/accel_fs/gyro_fs/dlpf_cfg are also needed to
        # reopen+reconfigure the sensor after a power-loss reconnect, so
        # keep them around rather than only passing them once to MPU6050().
        self.sensor_kwargs = dict(
            bus_num=self.get_parameter('bus_num').value,
            address=self.get_parameter('address').value,
            accel_fs=self.get_parameter('accel_fs_g').value,
            gyro_fs=self.get_parameter('gyro_fs_dps').value,
            dlpf_cfg=self.get_parameter('dlpf_cfg').value,
        )
        self.declare_parameter('reconnect_interval_s', 1.0)
        self.reconnect_interval_s = self.get_parameter('reconnect_interval_s').value

        self.sensor = None
        self.connected = False
        self._connect(initial=True)

        self.pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.timer = self.create_timer(1.0 / rate_hz, self._publish)
        self.get_logger().info('mpu6050 is UP!')

    def _connect(self, initial=False):
        """(Re)open the I2C bus and replay the sensor's init sequence.

        Needed after a power-rail cut, not just a dropped read -- the chip
        forgets its config registers (wake state, sample rate, full-scale
        ranges) when power returns, so a fresh MPU6050() must be built
        rather than reusing the old bus handle.
        """
        try:
            if self.sensor is not None:
                try:
                    self.sensor.close()
                except OSError:
                    pass
            self.sensor = MPU6050(**self.sensor_kwargs)
            self.connected = True
            if not initial:
                self.get_logger().info('mpu6050 reconnected, resuming publishing.')
            return True
        except OSError as exc:
            self.sensor = None
            self.connected = False
            # rclpy's logger forbids alternating severities at the same
            # call site, so use two distinct call sites rather than one
            # with a dynamically chosen level.
            if initial:
                self.get_logger().error(
                    f'mpu6050 not reachable on I2C ({exc}) at startup; will '
                    'keep retrying in the background.'
                )
            else:
                self.get_logger().warn(
                    f'mpu6050 still not reachable on I2C ({exc}); retrying.'
                )
            return False

    def _publish(self):
        if not self.connected:
            self._try_reconnect()
            if not self.connected:
                return

        try:
            ax, ay, az = self.sensor.read_accel_mps2()
            gx, gy, gz = self.sensor.read_gyro_rps()
        except OSError as exc:
            # Sensor power was likely cut mid-read (or the bus glitched).
            # Drop this sample, mark disconnected, and let the reconnect
            # timer bring it back once power returns -- never crash the
            # node, since speed_estimator falling back to vision-only is
            # far preferable to losing the whole IMU pipeline.
            self.connected = False
            self.get_logger().warn(
                f'mpu6050 lost I2C communication ({exc}); will retry every '
                f'{self.reconnect_interval_s:.1f}s.', throttle_duration_sec=5.0,
            )
            return

        ax -= self.accel_bias[0]
        ay -= self.accel_bias[1]
        az -= self.accel_bias[2]
        gx -= self.gyro_bias[0]
        gy -= self.gyro_bias[1]
        gz -= self.gyro_bias[2]

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.orientation_covariance = ORIENTATION_UNKNOWN_COV

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance = self.accel_covariance

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance = self.gyro_covariance

        self.pub.publish(msg)

    def _try_reconnect(self):
        now = self.get_clock().now()
        last = getattr(self, '_last_reconnect_attempt', None)
        if last is not None:
            elapsed = (now - last).nanoseconds / 1e9
            if elapsed < self.reconnect_interval_s:
                return
        self._last_reconnect_attempt = now
        self._connect()


def main(args=None):
    rclpy.init(args=args)
    node = MPU6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.sensor is not None:
            node.sensor.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
