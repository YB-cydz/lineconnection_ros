import glob
import os

from setuptools import find_packages, setup

package_name = 'tiansuo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/sim_ctrl.yaml', 'config/xlinker_bimanual.yaml']),
        (os.path.join('share', package_name, 'launch'),
            glob.glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lin',
    maintainer_email='2152685808@qq.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'zmq_node = tiansuo.zmq_node:main',
            'teleop_node = tiansuo.teleop_node:main',
            'teleop_simple_node = tiansuo.teleop_simple_node:main',
            'teleop_retarget_node = tiansuo.teleop_retarget_node:main',
            'teleop_read_node = tiansuo.teleop_read_node:main',
        ],
    },
)
