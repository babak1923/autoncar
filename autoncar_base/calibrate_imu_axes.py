#!/usr/bin/env python3
"""
Interactive helper to find the MPU6050-to-base_link axis mapping used by
speed_estimator's chassis IMU mode (imu_mount: chassis).

base_link (REP-103): X=forward, Y=left, Z=up. The MPU6050 reports its own
raw X/Y/Z, which may be rotated/flipped relative to that -- this script has
you do three simple physical motions and figures out, for each one, which
raw axis reacted and with what sign, so the yaml's axis-map/sign params can
be filled in without reading raw numbers by hand.

Run with the mpu6050 node already running (`ros2 run autoncar_base mpu6050`)
and the car free to move on a flat surface/bench.
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

AXIS_NAMES = ('x', 'y', 'z')


def mean(values):
    return sum(values) / len(values)


class AxisSampler(Node):
    """Collects imu/data_raw samples for a fixed window on demand."""

    def __init__(self):
        super().__init__('calibrate_imu_axes')
        self.samples = []
        self.collecting = False
        self.create_subscription(Imu, 'imu/data_raw', self._cb, 50)

    def _cb(self, msg):
        if not self.collecting:
            return
        self.samples.append((
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
        ))

    def record(self, duration_s):
        """Spin and collect samples for duration_s seconds, return them."""
        self.samples = []
        self.collecting = True
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.collecting = False
        return self.samples


def wait_for_enter(prompt):
    try:
        input(prompt)
    except EOFError:
        pass


def dominant_axis(vector):
    """Return (index, sign) of the largest-magnitude component."""
    idx = max(range(3), key=lambda i: abs(vector[i]))
    sign = 1.0 if vector[idx] >= 0 else -1.0
    return idx, sign


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--still-duration', type=float, default=1.5,
        help='Seconds to sample while stationary (default 1.5)',
    )
    parser.add_argument(
        '--motion-duration', type=float, default=2.0,
        help='Seconds to sample during each rotate/push motion (default 2.0)',
    )
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = AxisSampler()

    print(__doc__)
    print('=' * 70)

    # --- Step 1: gravity / "up" axis ---------------------------------
    wait_for_enter(
        '\nStep 1/3: Gravity axis\n'
        '  Place the sensor flat and completely still, then press Enter... '
    )
    still_samples = node.record(parsed.still_duration)
    if len(still_samples) < 2:
        print('No samples received -- is `ros2 run autoncar_base mpu6050` running?')
        node.destroy_node()
        rclpy.shutdown()
        return
    ax, ay, az = (mean([s[i] for s in still_samples]) for i in range(3))
    up_idx, up_sign = dominant_axis((ax, ay, az))
    print(f'  raw accel mean: x={ax:.3f} y={ay:.3f} z={az:.3f} m/s^2')
    print(f'  -> up axis = raw {AXIS_NAMES[up_idx]} (index {up_idx}), sign {up_sign:+.0f}')

    # --- Step 2: yaw axis ----------------------------------------------
    wait_for_enter(
        '\nStep 2/3: Yaw axis\n'
        '  Starting from rest, slowly rotate the car/sensor flat about 90 '
        'degrees to the LEFT (counter-clockwise as seen from above), taking '
        'about a second or two, then press Enter and it will sample for '
        f'{parsed.motion_duration:.1f}s -- start turning right after you '
        'press Enter... '
    )
    yaw_samples = node.record(parsed.motion_duration)
    if len(yaw_samples) < 2:
        print('No samples received during the motion window -- try again.')
        node.destroy_node()
        rclpy.shutdown()
        return
    # Integrate each raw gyro axis over the window (trapezoidal not needed --
    # just comparing relative magnitude/sign between axes).
    dt_est = parsed.motion_duration / len(yaw_samples)
    gyro_integral = [0.0, 0.0, 0.0]
    for s in yaw_samples:
        for i in range(3):
            gyro_integral[i] += s[3 + i] * dt_est
    yaw_idx, yaw_sign = dominant_axis(gyro_integral)
    print(
        f'  integrated raw gyro: x={gyro_integral[0]:.3f} y={gyro_integral[1]:.3f} '
        f'z={gyro_integral[2]:.3f} rad'
    )
    print(f'  -> yaw axis = raw {AXIS_NAMES[yaw_idx]} (index {yaw_idx}), sign {yaw_sign:+.0f}')

    # --- Step 3: forward axis -------------------------------------------
    wait_for_enter(
        '\nStep 3/3: Forward axis\n'
        '  Starting from rest, give the car a firm, brief push FORWARD '
        '(then let it coast/stop), then press Enter and it will sample for '
        f'{parsed.motion_duration:.1f}s -- push right after you press '
        'Enter... '
    )
    fwd_samples = node.record(parsed.motion_duration)
    if len(fwd_samples) < 2:
        print('No samples received during the motion window -- try again.')
        node.destroy_node()
        rclpy.shutdown()
        return
    dt_est = parsed.motion_duration / len(fwd_samples)
    accel_integral = [0.0, 0.0, 0.0]
    for s in fwd_samples:
        for i in range(3):
            v = s[i]
            if i == up_idx:
                v -= up_sign * 9.80665
            accel_integral[i] += v * dt_est
    fwd_idx, fwd_sign = dominant_axis(accel_integral)
    print(
        f'  integrated raw accel (gravity removed): x={accel_integral[0]:.3f} '
        f'y={accel_integral[1]:.3f} z={accel_integral[2]:.3f} m/s'
    )
    print(
        f'  -> forward axis = raw {AXIS_NAMES[fwd_idx]} (index {fwd_idx}), '
        f'sign {fwd_sign:+.0f}'
    )

    node.destroy_node()
    rclpy.shutdown()

    if len({up_idx, yaw_idx, fwd_idx}) < 2:
        print(
            '\nWARNING: forward and up axes came out the same -- the push in '
            'step 3 was probably too weak/noisy relative to gravity. Rerun '
            'step 3 with a firmer push, or ignore forward-axis accuracy if '
            "you don't rely on IMU-only speed bridging."
        )

    # left axis = whichever raw index isn't up or forward
    left_idx = ({0, 1, 2} - {up_idx, fwd_idx}).pop() if len({up_idx, fwd_idx}) == 2 else 1
    # Sign for left is not independently measured (would need a lateral
    # push); default to a right-handed frame (left = up x forward) sign,
    # which is correct for the common case of an axis-aligned mount.
    left_sign = 1.0

    print('\n' + '=' * 70)
    print('Paste into config/speed_estimator_mpu6050.yaml:\n')
    print(f'    imu_gyro_yaw_index: {yaw_idx}')
    print(f'    imu_gyro_yaw_sign: {yaw_sign:.1f}')
    print(f'    imu_accel_axis_map: [{fwd_idx}, {left_idx}, {up_idx}]')
    print(f'    imu_accel_axis_signs: [{fwd_sign:.1f}, {left_sign:.1f}, {up_sign:.1f}]')
    print('    imu_gravity_axis_index: 2')
    print('    imu_gravity_sign: 1.0')
    print(
        '\nNote: the left-axis sign above is a best guess (not directly '
        'measured -- would need a sideways push to confirm). If lateral '
        'motion/yaw ever looks mirrored during testing, flip that sign.'
    )


if __name__ == '__main__':
    main()
