#!/usr/bin/env python3
"""
Standalone helper to derive MPU6050 bias offsets and noise stddevs.

Set the sensor on a flat, level, stationary surface, then run this node
(the mpu6050 node must already be running/publishing imu/data_raw). It
collects a fixed window of samples, computes the mean and stddev of each
accel/gyro axis, and prints values ready to paste into config/mpu6050.yaml.

Gyro bias is the raw mean (a stationary sensor should read ~0 rad/s on all
three axes). Accel bias is the mean with gravity left in on whichever axis
reads ~+9.80665 m/s^2 flat -- that axis's bias is reported relative to
+g, not to 0, so subtracting it at publish time doesn't cancel gravity.
"""
import argparse

from autoncar_base.mpu6050_driver import GRAVITY_MPS2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def mean(values):
    return sum(values) / len(values)


def stddev(values, avg):
    if len(values) < 2:
        return 0.0
    variance = sum((v - avg) ** 2 for v in values) / (len(values) - 1)
    return variance ** 0.5


class CalibrateMPU6050(Node):

    def __init__(self, duration_s):
        super().__init__('calibrate_mpu6050')
        self.duration_s = duration_s
        self.samples = []
        self.start_time = None
        self.create_subscription(Imu, 'imu/data_raw', self._cb, 50)
        self.get_logger().info(
            f'Recording {duration_s:.1f}s of imu/data_raw. Keep the sensor '
            'flat, level, and completely still.'
        )

    def _cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start_time is None:
            self.start_time = t
        self.samples.append((
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
        ))
        if t - self.start_time >= self.duration_s:
            raise SystemExit


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--duration', type=float, default=2.0, help='Sample window in seconds (default 2.0)'
    )
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = CalibrateMPU6050(parsed.duration)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    samples = node.samples
    node.destroy_node()
    rclpy.shutdown()

    if len(samples) < 2:
        print('Not enough samples collected -- is the mpu6050 node running?')
        return

    ax, ay, az, gx, gy, gz = (list(col) for col in zip(*samples))
    axm, aym, azm = mean(ax), mean(ay), mean(az)
    gxm, gym, gzm = mean(gx), mean(gy), mean(gz)
    axs, ays, azs = stddev(ax, axm), stddev(ay, aym), stddev(az, azm)
    gxs, gys, gzs = stddev(gx, gxm), stddev(gy, gym), stddev(gz, gzm)

    up_axis = max(range(3), key=lambda i: abs((axm, aym, azm)[i]))
    accel_bias = [axm, aym, azm]
    accel_bias[up_axis] -= GRAVITY_MPS2 if accel_bias[up_axis] >= 0 else -GRAVITY_MPS2

    print(f'\n{len(samples)} samples collected.')
    print(f'Raw accel mean (m/s^2): x={axm:.4f} y={aym:.4f} z={azm:.4f}')
    print(f'  -> largest-magnitude axis (index {up_axis}) assumed to be "up" against gravity.')
    print(f'Raw gyro mean  (rad/s): x={gxm:.4f} y={gym:.4f} z={gzm:.4f}')
    print(f'Accel stddev   (m/s^2): x={axs:.5f} y={ays:.5f} z={azs:.5f}')
    print(f'Gyro stddev    (rad/s): x={gxs:.5f} y={gys:.5f} z={gzs:.5f}')

    print(
        '\nPaste into config/mpu6050.yaml:\n'
        f'    linear_acceleration_bias: [{accel_bias[0]:.4f}, {accel_bias[1]:.4f}, '
        f'{accel_bias[2]:.4f}]\n'
        f'    angular_velocity_bias: [{gxm:.4f}, {gym:.4f}, {gzm:.4f}]\n'
        f'    linear_acceleration_stddev: {max(axs, ays, azs):.5f}\n'
        f'    angular_velocity_stddev: {max(gxs, gys, gzs):.5f}'
    )


if __name__ == '__main__':
    main()
