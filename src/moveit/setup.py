"""天一二号双臂机器人 MoveIt2 规划包的 setuptools 安装脚本。"""

import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'moveit'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=['moveit', 'moveit.*'], exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # MoveIt 配置 + RViz 配置 + 启动文件 + 配置生成脚本
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        # tianyi2.srdf 也安装到 share 根目录，消除 MoveItConfigsBuilder 的自动探测警告
        (os.path.join('share', package_name), ['config/tianyi2.srdf']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lin',
    maintainer_email='2152685808@qq.com',
    description='天一二号双臂机器人 MoveIt2 规划器：接收目标位姿话题，在 RViz 中规划执行。',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'planning_node = moveit.planning_node:main',
            'scene_setup = moveit.scene_objects:main',
        ],
    },
)
