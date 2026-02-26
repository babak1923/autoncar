#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist
from autoncar_base.pca9685_driver import PCA9685
from std_msgs.msg import Bool

# Channel assignments
STEERING_CHANNEL = 0
SERVO2_CHANNEL   = 1
IN2_CHANNEL      = 4
IN1_CHANNEL      = 5
ENA_CHANNEL      = 6
LED_CHANNEL      = 7

# PCA9685 uses 12-bit PWM (0–4095)
PWM_MAX = 4095
PWM_OFF = 0

pca = PCA9685(bus_num=7, address=0x40, freq=50)

# Initialize positions
pca.set_angle(STEERING_CHANNEL, 100)
pca.set_angle(SERVO2_CHANNEL, 5)


def led(state):
    if state:
        pca.set_pwm(LED_CHANNEL, PWM_MAX)
    else:
        pca.set_pwm(LED_CHANNEL, 0)


def rerange(value, old_max=2.0):
    """Map a value from [0, old_max] to [0, 4095]."""
    value = max(0.0, min(value, old_max))
    return int((value / old_max) * PWM_MAX)


def map_value_to_range(
    value,
    joy_range_min=-1,
    joy_range_max=1,
    steering_servo_min=70,
    steering_servo_max=130,
):
    value = (max(min(value, joy_range_max), joy_range_min))
    normalized_value = (value - joy_range_min) / (joy_range_max - joy_range_min)
    mapped_value = steering_servo_min + normalized_value * (
        steering_servo_max - steering_servo_min
    )
    return mapped_value


class MotorCommanderNode(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_elec")
        self.x = 0.0
        self.yaw = 0.0
        self.led_start()
        
        self.subscription = self.create_subscription(
            Twist, "/cmd_vel", self.callback, 10
        )
        self.subscription = self.create_subscription(
            Bool, "/lamp", self.ledCallback, 10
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

    def ledCallback(self,data):
        # self.get_logger().info(data)
        led(data.data)
        
    def control_loop(self):
        x = self.x
        yaw = self.yaw
        speed = rerange(abs(x))

        self.get_logger().debug(f"speed pwm: {speed}")

        pca.set_pwm(ENA_CHANNEL, speed)

        if x < 0:
            pca.set_pwm(IN2_CHANNEL, PWM_MAX)
            pca.set_pwm(IN1_CHANNEL, PWM_OFF)
        else:
            pca.set_pwm(IN1_CHANNEL, PWM_MAX)
            pca.set_pwm(IN2_CHANNEL, PWM_OFF)

        pca.set_angle(STEERING_CHANNEL, int(map_value_to_range(yaw)))


def main(args=None):
    rclpy.init(args=args)
    node = MotorCommanderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pca.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
