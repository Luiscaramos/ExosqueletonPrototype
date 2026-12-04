import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mano_mediapipe'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mcr2',
    maintainer_email='mcr2@todo.todo',
    description='Angulos de la mano con MediaPipe (camara) y conversion del ESP32',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mediapipe_node = mano_mediapipe.mediapipe_node:main',
            'porcentaje_a_angulos = mano_mediapipe.porcentaje_a_angulos:main',
        ],
    },
)
