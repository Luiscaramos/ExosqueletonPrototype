"""Filtro de Kalman (MediaPipe + ESP32) con los parametros de config/kalman.yaml.

Uso:
  ros2 launch exo_fusion kalman.launch.py
  ros2 launch exo_fusion kalman.launch.py config:=/ruta/a/otro.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('exo_fusion'), 'config', 'kalman.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config,
                              description='YAML con los parametros del filtro'),
        Node(package='exo_fusion', executable='kalman_node', name='kalman',
             output='screen', parameters=[LaunchConfiguration('config')]),
    ])
