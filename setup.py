from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'autoncar_base'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sj',
    maintainer_email='daniel.hnr84@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'base = autoncar_base.motor_commander:main',
            'speed_estimator = autoncar_base.speed_estimator_node:main',
            'calibrate_speed_scale = autoncar_base.calibrate_speed_scale:main',
            'speed_monitor = autoncar_base.speed_monitor:main',
            'mpu6050 = autoncar_base.mpu6050_node:main',
            'calibrate_mpu6050 = autoncar_base.calibrate_mpu6050:main',
            'calibrate_imu_axes = autoncar_base.calibrate_imu_axes:main',
        ],
    },
)
