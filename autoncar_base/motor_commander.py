#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist
from autoncar_base.pca9685_driver import PCA9685
from std_msgs.msg import Bool

# Channel assignments
STEERING_CHANNEL = 1
THROTTLE_CHANNEL = 0
LED_CHANNEL      = 7

# PCA9685 uses 12-bit PWM (0–4095)
PWM_MAX = 4095
PWM_OFF = 0

pca = PCA9685(bus_num=7, address=0x40, freq=50)

# Initialize positions
pca.set_angle(STEERING_CHANNEL, 100)
pca.set_angle(THROTTLE_CHANNEL, 90)  # Neutral/stop


def led(state):
    if state:
        pca.set_pwm(LED_CHANNEL, PWM_MAX)
    else:
        pca.set_pwm(LED_CHANNEL, PWM_OFF)


def map_throttle(linear_x, input_min=-2.0, input_max=2.0, angle_min=0, angle_max=180):
    """Map linear.x [-2, 2] to throttle servo angle [0, 180].
    -2 → 0°  (full reverse)
     0 → 90° (neutral/stop)
    +2 → 180° (full forward)
    """
    linear_x = max(input_min, min(-linear_x, input_max))
    normalized = (linear_x - input_min) / (input_max - input_min)
    return int(angle_min + normalized * (angle_max - angle_min))


def map_steering(value, joy_min=-1.0, joy_max=1.0, servo_min=70, servo_max=130):
    """Map angular.z [-1, 1] to steering servo angle [70, 130]."""
    value = max(joy_min, min(value, joy_max))
    normalized = (value - joy_min) / (joy_max - joy_min)
    return int(servo_min + normalized * (servo_max - servo_min))


class MotorCommanderNode(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_elec")
        # Caps the raw /cmd_vel input to the open-loop throttle mapping below.
        # This is NOT a verified real-world speed limit -- there's no speed
        # feedback closing the loop here yet (see speed_estimator_node.py /
        # /vehicle/speed for that). A future closed-loop controller should
        # use its own target_speed_mps concept instead of this one.
        self.declare_parameter("throttle_input_limit_mps", 2.0)
        self.throttle_input_limit_mps = self.get_parameter("throttle_input_limit_mps").value

        self.x = 0.0
        self.yaw = 0.0
        self.led_start()

        self.subscription = self.create_subscription(
            Twist, "/cmd_vel", self.callback, 10
        )
        self.led_subscription = self.create_subscription(
            Bool, "/lamp", self.led_callback, 10
        )
        # 20 Hz control loop
        self.timer = self.create_timer(1.0 / 20.0, self.control_loop)
        self.get_logger().info("cmd_vel_to_elec is UP!")

    def led_start(self):
        state = False
        for i in range(15):
            led(state)
            state = not state
            time.sleep(0.05)
        led(False)

    def callback(self, data):
        self.x = data.linear.x
        self.yaw = data.angular.z

    def led_callback(self, data):
        led(data.data)

    def control_loop(self):
        x = self.x
        yaw = self.yaw

        throttle_angle = map_throttle(
            x,
            input_min=-self.throttle_input_limit_mps,
            input_max=self.throttle_input_limit_mps,
        )
        steering_angle = map_steering(yaw)

        self.get_logger().debug(
            f"throttle angle: {throttle_angle}°  steering angle: {steering_angle}°"
        )

        pca.set_angle(THROTTLE_CHANNEL, throttle_angle)
        pca.set_angle(STEERING_CHANNEL, steering_angle)


def main(args=None):
    rclpy.init(args=args)
    node = MotorCommanderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pca.set_angle(THROTTLE_CHANNEL, 90)  # Return throttle to neutral on shutdown
        pca.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()