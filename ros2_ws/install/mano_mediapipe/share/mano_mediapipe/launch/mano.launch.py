from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    camera = LaunchConfiguration('camera')
    hand = LaunchConfiguration('hand')
    show_image = LaunchConfiguration('show_image')
    esp32 = LaunchConfiguration('esp32')
    plot = LaunchConfiguration('plot')

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='0',
                              description='Indice de la camara (0 = /dev/video0)'),
        DeclareLaunchArgument('hand', default_value='Right',
                              description='Mano a seguir: Right o Left'),
        DeclareLaunchArgument('show_image', default_value='true',
                              description='Mostrar ventana con la camara'),
        DeclareLaunchArgument('esp32', default_value='true',
                              description='Convertir /esp32/dedos (%) a angulos'),
        DeclareLaunchArgument('plot', default_value='true',
                              description='Abrir PlotJuggler'),

        # Camara + MediaPipe -> /mano_mp/angulos
        Node(
            package='mano_mediapipe',
            executable='mediapipe_node',
            name='mano_mediapipe',
            output='screen',
            parameters=[{
                'camera': ParameterValue(camera, value_type=int),
                'hand': hand,
                'show_image': ParameterValue(show_image, value_type=bool),
            }],
        ),

        # ESP32 (%) -> /esp32/angulos
        Node(
            package='mano_mediapipe',
            executable='porcentaje_a_angulos',
            name='porcentaje_a_angulos',
            output='screen',
            condition=IfCondition(esp32),
        ),

        # Graficas
        Node(
            package='plotjuggler',
            executable='plotjuggler',
            name='plotjuggler',
            condition=IfCondition(plot),
        ),
    ])
