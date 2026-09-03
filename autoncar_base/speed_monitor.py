#!/usr/bin/env python3
"""Human-readable console printout of /vehicle/speed for live tuning/debugging."""
import math

from geometry_msgs.msg import TwistWithCovarianceStamped
import rclpy
from rclpy.node import Node


class SpeedMonitorNode(Node):

    def __init__(self):
        super().__init__('speed_monitor')
        self.create_subscription(
            TwistWithCovarianceStamped, '/vehicle/speed', self._cb, 10
        )
        self.get_logger().info('speed_monitor is UP! Listening on /vehicle/speed')

    def _cb(self, msg):
        speed = msg.twist.twist.linear.x
        variance = msg.twist.covariance[0]
        sigma = math.sqrt(variance) if variance > 0.0 else 0.0
        confidence = 'good' if sigma < 0.1 else ('ok' if sigma < 0.5 else 'poor')
        print(
            f'\rspeed: {speed:6.2f} m/s   '
            f'({speed * 3.6:6.2f} km/h)   conf: {confidence:4s} (+/-{sigma:.2f} m/s)  ',
            end='', flush=True,
        )


def main(args=None):
    rclpy.init(args=args)
    node = SpeedMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
