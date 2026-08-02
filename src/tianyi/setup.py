import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tianyi'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lin',
    maintainer_email='2152685808@qq.com',
    description='Real robot relay and RViz visualization for tianyi2.0 humanoid robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_relay_node = tianyi.robot_relay_node:main',
            'motion_record_node = tianyi.motion_record_node:main',
            'motion_replay_node = tianyi.motion_replay_node:main',
            'sim_bridge_node = tianyi.sim_bridge_node:main',
            'ctrl_node = tianyi.ctrl_node:main',
            'g2_ctrl_node = tianyi.g2_ctrl_node:main',

        ],
    },
)
