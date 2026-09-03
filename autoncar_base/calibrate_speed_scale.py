#!/usr/bin/env python3
"""
Standalone helper to derive empirical_scale_correction.

Drive/push the car a known, tape-measured distance while this node
integrates the published /vehicle/speed. On Ctrl+C it prints the integrated
distance and prompts for the true distance, then prints the scale factor to
hand-copy into config/speed_estimator.yaml. Repeat at a couple of different
speeds and average -- a single run is fragile.
"""
from geometry_msgs.msg import TwistWithCovarianceStamped
import rclpy
from rclpy.node import Node


class CalibrateSpeedScale(Node):

    def __init__(self):
        super().__init__('calibrate_speed_scale')
        self.distance = 0.0
        self.last_time = None
        self.last_speed = 0.0
        self.create_subscription(
            TwistWithCovarianceStamped, '/vehicle/speed', self._cb, 10
        )
        self.get_logger().info(
            'Recording integrated distance from /vehicle/speed. Drive/push '
            'the car along a known measured distance, then Ctrl+C.'
        )

    def _cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        speed = msg.twist.twist.linear.x
        if self.last_time is not None:
            dt = t - self.last_time
            if dt > 0:
                self.distance += 0.5 * (speed + self.last_speed) * dt
        self.last_time = t
        self.last_speed = speed


def main(args=None):
    rclpy.init(args=args)
    node = CalibrateSpeedScale()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    integrated = node.distance
    node.destroy_node()
    rclpy.shutdown()

    print(f'\nIntegrated distance: {integrated:.3f} m')
    try:
        true_distance = float(input('Enter the tape-measured true distance (m): '))
    except (ValueError, EOFError):
        print('No valid distance entered, skipping scale calculation.')
        return

    if integrated == 0:
        print('Integrated distance is zero, cannot compute a scale correction.')
        return

    correction = true_distance / integrated
    print(
        f'empirical_scale_correction = {correction:.4f}\n'
        'Copy this value into config/speed_estimator.yaml'
    )


if __name__ == '__main__':
    main()
