import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'captury_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mcr2',
    maintainer_email='mcr2@todo.todo',
    description='Puente CapturyLive -> ROS 2 (mano y dedos)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bridge_node = captury_bridge.bridge_node:main',
        ],
    },
)
