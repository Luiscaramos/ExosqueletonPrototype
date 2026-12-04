import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('captury_bridge'), 'config', 'captury.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='192.168.4.1',
                              description='IP de la computadora con CapturyLive'),
        Node(
            package='captury_bridge',
            executable='bridge_node',
            name='captury_bridge',
            output='screen',
            parameters=[{
                'host': LaunchConfiguration('host'),
                'port': 2101,
                'hand_joint': 49,
                'finger_first': 50,
                'finger_last': 70,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
        ),
    ])
