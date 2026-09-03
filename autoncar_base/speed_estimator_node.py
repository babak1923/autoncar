#!/usr/bin/env python3
"""
Vision-based forward speed estimator for a car with no wheel encoders.

Fuses D435i ground-plane optical flow (infra1 stream) with the onboard IMU
via a complementary filter, and corrects the mount's calibrated tilt angle
in real time using a leaky-integrated gyro pitch rate to absorb transient
vibration/bounce. Publishes geometry_msgs/TwistWithCovarianceStamped on
/vehicle/speed (frame_id=base_link) and nav_msgs/Odometry on /vehicle/odom
(frame_id=odom, child_frame_id=base_link).

Position is dead-reckoned by integrating the body-frame velocity into the
odom frame using a yaw estimate that is itself dead-reckoned from the gyro
z-rate. With no absolute heading reference (no magnetometer/GPS), yaw -- and
therefore position -- drifts unbounded over time; this is only intended for
short-horizon control-loop feedback, not long-duration localization.
"""
import math

from autoncar_base.ground_projection import rotation_matrix_cam_to_base
from autoncar_base.mpu6050_driver import GRAVITY_MPS2
from autoncar_base.vision_speed_tracker import VisionSpeedTracker
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu


def clamp(value, lo, hi):
    return max(lo, min(value, hi))


def mono8_to_gray(msg):
    """
    Convert a mono8 sensor_msgs/Image into a 2D numpy array, no cv_bridge.

    Avoids cv_bridge because its apt-packaged compiled extension is only
    ABI-compatible with numpy<2, while this project's opencv-python build
    requires numpy>=2 -- the two can't coexist, so a plain numpy reshape
    sidesteps the conflict entirely for this single known encoding.
    """
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    return arr.reshape(msg.height, msg.step)[:, : msg.width]


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class SpeedEstimatorNode(Node):

    def __init__(self):
        super().__init__('speed_estimator')

        self._declare_parameters()
        self._read_parameters()

        self.tracker = VisionSpeedTracker(
            roi_row_min_frac=self.roi_row_min_frac,
            roi_row_max_frac=self.roi_row_max_frac,
            max_corners=self.max_corners,
            quality_level=self.quality_level,
            min_distance=self.min_distance,
            block_size=self.block_size,
            win_size=(self.win_size, self.win_size),
            max_level=self.max_level,
            redetect_frac=self.redetect_frac,
        )

        self.fx = self.fy = self.cx = self.cy = None
        self.delta_theta = 0.0
        self.current_theta_total = self.baseline_tilt_rad
        self.v_hat = 0.0
        self.yaw = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self.last_imu_time = None
        self.last_image_time = None

        self.create_subscription(
            CameraInfo, 'infra1/camera_info', self._camera_info_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, 'infra1/image_rect_raw', self._image_cb, qos_profile_sensor_data
        )
        self.create_subscription(Imu, 'imu', self._imu_cb, qos_profile_sensor_data)

        self.pub = self.create_publisher(TwistWithCovarianceStamped, '/vehicle/speed', 10)
        self.odom_pub = self.create_publisher(Odometry, '/vehicle/odom', 10)
        self.get_logger().info('speed_estimator is UP!')

    def _declare_parameters(self):
        p = self.declare_parameter
        p('mount_height_m', 0.20)
        p('mount_tilt_deg', 15.0)
        p('tilt_clamp_deg', 8.0)
        p('tilt_tau_s', 0.5)
        p('roi_row_min_frac', 0.4)
        p('roi_row_max_frac', 0.9)
        p('max_corners', 150)
        p('quality_level', 0.01)
        p('min_distance', 7.0)
        p('block_size', 7)
        p('win_size', 15)
        p('max_level', 2)
        p('redetect_frac', 0.3)
        p('w_max', 0.9)
        p('w_min', 0.05)
        p('sigma_ref', 0.10)
        p('n_min', 15)
        p('n_hard_min', 5)
        p('sigma_reject', 2.0)
        p('imu_only_variance', 1.0)
        p('empirical_scale_correction', 1.0)
        # Verify these empirically during bring-up (rotate/tilt the camera by
        # hand and watch raw /imu output) rather than trusting the datasheet.
        # imu_gyro_pitch_index=1 (y) was never independently hardware-verified
        # and is now suspect: a physical yaw-only rotation test showed y is
        # the yaw axis, so pitch is likely on a different channel -- re-check
        # by tilting the camera up/down by hand and reading raw /imu output.
        p('imu_gyro_pitch_index', 1)
        p('imu_gyro_pitch_sign', 1.0)
        p('imu_gyro_yaw_index', 1)
        p('imu_gyro_yaw_sign', 1.0)
        p('imu_accel_axis_map', [0, 1, 2])
        p('imu_accel_axis_signs', [1.0, 1.0, 1.0])
        # 'camera': IMU is rigidly mounted to the tilted camera -- accel is
        #   rotated into base_link via the live tilt estimate
        #   (rotation_matrix_cam_to_base), and gyro pitch-rate drives the
        #   tilt-drift correction below.
        # 'chassis': IMU sits flat on the vehicle body (e.g. MPU6050 on the
        #   chassis) -- axes are already ~base_link-aligned modulo a fixed
        #   permutation/sign, so accel is used directly with no tilt
        #   rotation, gravity is subtracted on the up axis, and the
        #   tilt-drift correction is skipped entirely (there is no camera
        #   tilt to track).
        p('imu_mount', 'camera')
        p('imu_gravity_axis_index', 2)
        p('imu_gravity_sign', 1.0)

    def _read_parameters(self):
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.height = g('mount_height_m')
        self.baseline_tilt_rad = math.radians(g('mount_tilt_deg'))
        self.tilt_clamp_rad = math.radians(g('tilt_clamp_deg'))
        self.tilt_min_rad = self.baseline_tilt_rad - self.tilt_clamp_rad
        self.tilt_max_rad = self.baseline_tilt_rad + self.tilt_clamp_rad
        self.tilt_tau_s = g('tilt_tau_s')
        self.roi_row_min_frac = g('roi_row_min_frac')
        self.roi_row_max_frac = g('roi_row_max_frac')
        self.max_corners = g('max_corners')
        self.quality_level = g('quality_level')
        self.min_distance = g('min_distance')
        self.block_size = g('block_size')
        self.win_size = g('win_size')
        self.max_level = g('max_level')
        self.redetect_frac = g('redetect_frac')
        self.w_max = g('w_max')
        self.w_min = g('w_min')
        self.sigma_ref = g('sigma_ref')
        self.n_min = g('n_min')
        self.n_hard_min = g('n_hard_min')
        self.sigma_reject = g('sigma_reject')
        self.imu_only_variance = g('imu_only_variance')
        self.empirical_scale_correction = g('empirical_scale_correction')
        self.gyro_pitch_index = g('imu_gyro_pitch_index')
        self.gyro_pitch_sign = g('imu_gyro_pitch_sign')
        self.gyro_yaw_index = g('imu_gyro_yaw_index')
        self.gyro_yaw_sign = g('imu_gyro_yaw_sign')
        self.accel_axis_map = g('imu_accel_axis_map')
        self.accel_axis_signs = g('imu_accel_axis_signs')
        self.imu_mount = g('imu_mount')
        self.gravity_axis_index = g('imu_gravity_axis_index')
        self.gravity_sign = g('imu_gravity_sign')

    def _camera_info_cb(self, msg):
        if self.fx is not None:
            return
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]
        self.get_logger().info(
            f'Camera intrinsics cached: fx={self.fx:.2f} fy={self.fy:.2f} '
            f'cx={self.cx:.2f} cy={self.cy:.2f}'
        )

    def _imu_cb(self, msg):
        now = stamp_to_sec(msg.header.stamp)
        if self.last_imu_time is not None:
            dt = now - self.last_imu_time
            if dt > 0.0:
                gyro = (
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z,
                )
                yaw_rate = self.gyro_yaw_sign * gyro[self.gyro_yaw_index]
                self.yaw = math.atan2(
                    math.sin(self.yaw + yaw_rate * dt), math.cos(self.yaw + yaw_rate * dt)
                )

                accel_raw = (
                    msg.linear_acceleration.x,
                    msg.linear_acceleration.y,
                    msg.linear_acceleration.z,
                )
                accel_opt = [
                    self.accel_axis_signs[i] * accel_raw[self.accel_axis_map[i]]
                    for i in range(3)
                ]

                if self.imu_mount == 'chassis':
                    # Already ~base_link-aligned (fixed mount, no tilt to
                    # track) -- gravity still needs removing on the up axis
                    # since a flat accelerometer reads ~+g there at rest.
                    accel_opt[self.gravity_axis_index] -= (
                        self.gravity_sign * GRAVITY_MPS2
                    )
                    a_forward = accel_opt[0]
                else:
                    pitch_rate = self.gyro_pitch_sign * gyro[self.gyro_pitch_index]
                    decay = math.exp(-dt / self.tilt_tau_s)
                    self.delta_theta = clamp(
                        self.delta_theta * decay + pitch_rate * dt,
                        -self.tilt_clamp_rad,
                        self.tilt_clamp_rad,
                    )
                    self.current_theta_total = clamp(
                        self.baseline_tilt_rad + self.delta_theta,
                        self.tilt_min_rad,
                        self.tilt_max_rad,
                    )
                    r_cam_to_base = rotation_matrix_cam_to_base(self.current_theta_total)
                    a_forward = sum(r_cam_to_base[0][j] * accel_opt[j] for j in range(3))

                self.v_hat += a_forward * dt
        self.last_imu_time = now

    def _image_cb(self, msg):
        if self.fx is None:
            return  # wait for camera_info

        now = stamp_to_sec(msg.header.stamp)
        gray = mono8_to_gray(msg)

        if self.last_image_time is None:
            self.last_image_time = now
            self.tracker.update(
                gray, 1.0, self.fx, self.fy, self.cx, self.cy, self.height,
                self.current_theta_total,
            )
            return

        dt = now - self.last_image_time
        if dt <= 0.0:
            return
        self.last_image_time = now

        v_vis, vy_vis, sigma_vis, n = self.tracker.update(
            gray, dt, self.fx, self.fy, self.cx, self.cy, self.height,
            self.current_theta_total,
        )

        if math.isfinite(sigma_vis):
            w = self.w_max * self.sigma_ref / (self.sigma_ref + sigma_vis)
        else:
            w = 0.0
        if n < self.n_min:
            w *= n / self.n_min
        w = clamp(w, self.w_min, self.w_max)
        if n < self.n_hard_min or sigma_vis > self.sigma_reject:
            w = 0.0

        self.v_hat = (1.0 - w) * self.v_hat + w * v_vis
        speed = self.v_hat * self.empirical_scale_correction
        # Lateral has no IMU predict step (no yaw reference to correct
        # drift), so it's vision-only: the raw per-frame estimate when
        # accepted, 0.0 on reject rather than held/integrated.
        lateral_speed = vy_vis * self.empirical_scale_correction if w > 0.0 else 0.0

        # Body-frame velocity -> odom-frame displacement, using the
        # gyro-dead-reckoned yaw. Trapezoidal-free (forward Euler) since dt
        # is a single camera frame period, short enough that the error is
        # negligible next to the drift already inherent in dead reckoning.
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        self.pos_x += (speed * cos_yaw - lateral_speed * sin_yaw) * dt
        self.pos_y += (speed * sin_yaw + lateral_speed * cos_yaw) * dt

        if w >= 0.8 * self.w_max and n > 0:
            variance = (sigma_vis / math.sqrt(n)) ** 2
        else:
            variance = self.imu_only_variance

        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.twist.twist.linear.x = speed
        out.twist.twist.linear.y = lateral_speed
        cov = [0.0] * 36
        cov[0] = variance
        cov[7] = variance
        out.twist.covariance = cov
        self.pub.publish(out)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.pos_x
        odom.pose.pose.position.y = self.pos_y
        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance = [0.0] * 36
        odom.twist.twist.linear.x = speed
        odom.twist.twist.linear.y = lateral_speed
        odom.twist.covariance = cov
        self.odom_pub.publish(odom)

        self.get_logger().debug(
            f'v_vis={v_vis:.3f} vy_vis={vy_vis:.3f} sigma={sigma_vis:.3f} n={n} w={w:.2f} '
            f'theta={math.degrees(self.current_theta_total):.1f} speed={speed:.3f} '
            f'lateral={lateral_speed:.3f} yaw={math.degrees(self.yaw):.1f} '
            f'pos=({self.pos_x:.2f},{self.pos_y:.2f})'
        )


def main(args=None):
    rclpy.init(args=args)
    node = SpeedEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
