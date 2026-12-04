import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('captury_bridge'), 'config', 'captury.rviz')

    return LaunchDescription([
        Node(
            package='captury_bridge',
            executable='bridge_node',
            name='captury_bridge',
            output='screen',
            parameters=[{
                'host': '10.130.5.164',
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
