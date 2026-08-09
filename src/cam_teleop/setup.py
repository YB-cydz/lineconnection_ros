from setuptools import find_packages, setup

package_name = 'cam_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/cam_teleop.yaml']),
        ('share/' + package_name + '/launch', ['launch/cam_teleop.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lin',
    maintainer_email='2152685808@qq.com',
    description='Orbbec 深度相机 + MediaPipe 人体姿态遥操作（仿真）',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'orbbec_node = cam_teleop.orbbec_node:main',
            'arm_track_node = cam_teleop.arm_track_node:main',
        ],
    },
)
