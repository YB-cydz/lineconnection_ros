import os
from setuptools import find_packages, setup

package_name = 'testall'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lin',
    maintainer_email='2152685808@qq.com',
    description='Test utilities for MuJoCo simulation',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'joint_control_test = testall.joint_control_test:main',
            'moveit_test = testall.moveit_test:main',
            'gesture_test = testall.gesture_test:main',
            'motion_record_test = testall.motion_record_test:main',
            'teleop_read_test = testall.teleop_read_test:main',
            'cmd_freq_probe = testall.cmd_freq_probe:main',
        ],
    },
)
