"""
Full car bringup: D435i (infra1 + color, no depth/emitter), the chassis-
mounted MPU6050, the vision speed estimator, and the motor commander.

Color is enabled at a light 640x480x30 profile purely for remote monitoring
(rqt_image_view / RViz over .../color/image_raw/compressed) -- it plays no
part in speed estimation, which stays on the infra1 stream. Requires
ros-humble-image-transport-plugins for the /compressed topic to exist.

speed_estimator fuses infra1 ground-plane optical flow with the MPU6050
(imu/data_raw) rather than the D435i's onboard IMU: the MPU6050 sits flat
on the chassis, so speed_estimator_mpu6050.yaml sets imu_mount: chassis to
skip the camera-tilt rotation that only applies to a camera-rigid IMU. The
D435i's own gyro/accel are left disabled below since nothing consumes them.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    autoncar_base_share = get_package_share_directory('autoncar_base')
    realsense_share = get_package_share_directory('realsense2_camera')

    camera_name = 'camera'
    camera_namespace = 'camera'
    topic_prefix = f'/{camera_namespace}/{camera_name}'

    rs_overrides_yaml = os.path.join(
        autoncar_base_share, 'config', 'rs_d435i_overrides.yaml'
    )
    speed_estimator_yaml = os.path.join(
        autoncar_base_share, 'config', 'speed_estimator_mpu6050.yaml'
    )
    motor_commander_yaml = os.path.join(
        autoncar_base_share, 'config', 'motor_commander.yaml'

    )
    mpu6050_yaml = os.path.join(
        autoncar_base_share, 'config', 'mpu6050.yaml'
    )

    rs_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_share, 'launch', 'rs_launch.py')
        ),
        launch_arguments={
            'camera_name': camera_name,
            'camera_namespace': camera_namespace,
            'enable_color': 'true',
            'rgb_camera.color_profile': '1280,720,30',
            'enable_depth': 'true',
            'enable_infra1': 'true',
            'enable_infra2': 'false',
            'depth_module.infra_profile': '640,480,90',
            'enable_gyro': 'false',
            'enable_accel': 'false',
            'config_file': rs_overrides_yaml,
        }.items(),
    )

    speed_estimator_node = Node(
        package='autoncar_base',
        executable='speed_estimator',
        name='speed_estimator',
        output='screen',
        parameters=[speed_estimator_yaml],
        remappings=[
            ('infra1/image_rect_raw', f'{topic_prefix}/infra1/image_rect_raw'),
            ('infra1/camera_info', f'{topic_prefix}/infra1/camera_info'),
            ('imu', 'imu/data_raw'),
        ],
    )

    motor_commander_node = Node(
        package='autoncar_base',
        executable='base',
        name='cmd_vel_to_elec',
        output='screen',
        parameters=[motor_commander_yaml],
    )

    mpu6050_node = Node(
        package='autoncar_base',
        executable='mpu6050',
        name='mpu6050',
        output='screen',
        parameters=[mpu6050_yaml],
    )

    return LaunchDescription(
        [rs_launch, speed_estimator_node, motor_commander_node, mpu6050_node]
    )
