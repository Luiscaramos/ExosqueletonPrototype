import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'exo_fusion'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mcr2',
    maintainer_email='mcr2@todo.todo',
    description='Filtro de Kalman: fusiona MediaPipe y el ESP32 en los angulos de los dedos',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['kalman_node = exo_fusion.kalman_node:main']},
)
