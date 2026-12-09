"""Graba un rosbag con los datos CRUDOS de todas las fuentes, en el mismo reloj.

Fuentes (cada una se puede apagar con su argumento):
  - ESP32 (micro-ROS agent en Docker)  -> /esp32/sensores
  - CapturyLive (referencia, mano izq) -> /mano/angulos, /mano/articulaciones, /mano/posicion
  - Camara + MediaPipe (APAGADO por defecto) -> /mano_mp/angulos, /mano_mp/landmarks

Ademas arranca el extractor: mide las falanges una vez al empezar y, al
terminar, exporta el test para MATLAB (matlab/tests/test_<numero>.csv).

Uso:
  ros2 launch exo_registro registro.launch.py nombre:=sujeto1_abrir_cerrar
  ros2 launch exo_registro registro.launch.py rviz:=false         # sin RViz (abre por defecto)
  ros2 launch exo_registro registro.launch.py transporte:=udp     # ESP32 por WiFi
  ros2 launch exo_registro registro.launch.py captury:=false      # sin Captury
  ros2 launch exo_registro registro.launch.py tests:=~/mis_tests  # otra carpeta para el test
  ros2 launch exo_registro registro.launch.py exportar:=false     # solo el bag, sin test

El bag queda en <carpeta>/<nombre>_<fecha_hora>/. Ctrl+C para terminar.
Antes: cerrar el Monitor Serie del Arduino IDE y cualquier otro agente
(`docker ps`), porque el puerto del ESP32 solo lo puede usar uno.
"""
import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch_ros.actions import Node

# Nombre fijo del contenedor del agente: asi nunca quedan dos leyendo el mismo
# puerto (Ctrl+C no detiene el contenedor por si solo; ver mas abajo).
AGENTE = 'exo_micro_ros_agent'

# Lo que se graba. /mano/dedos (markers de RViz) NO: es solo visualizacion.
TOPICOS_ESP32 = [
    '/esp32/sensores',        # Float64MultiArray: [t_pub] + 4 dedos x (t_dist, dist mm, t_corr, corr mA, speed, set_point)
]
TOPICOS_CAPTURY = [
    '/mano/angulos',          # flexion (grados) por articulacion, hora de captura
    '/mano/articulaciones',   # muneca + articulaciones (posicion + orientacion)
    '/mano/posicion',         # muneca
    '/mano/nombres',          # nombre de cada pose de /mano/articulaciones (una vez)
]
TOPICOS_MEDIAPIPE = [
    '/mano_mp/angulos',       # 15 angulos (grados), sin suavizar
    '/mano_mp/landmarks',     # 21 puntos crudos de MediaPipe
]


def arrancar(context):
    a = dict(context.launch_configurations)
    acciones = []
    topicos = []

    # --- ESP32: micro-ROS agent ---
    if a['agente'] == 'true':
        if a['transporte'] == 'serial':
            args = ['serial', '--dev', a['dev'], '-b', '115200']
        else:
            args = ['udp4', '--port', '8888']
        # bash: quita un agente viejo, arranca el nuevo en segundo plano y, al
        # recibir Ctrl+C (SIGINT/SIGTERM del launch), detiene el contenedor.
        # (docker run sin terminal ignora Ctrl+C: el contenedor seguiria vivo.)
        docker_run = ' '.join([
            'docker', 'run', '--rm', '--name', AGENTE, '--net=host',
            '--privileged', '-v', '/dev:/dev', 'microros/micro-ros-agent:humble', *args])
        script = (f'docker rm -f {AGENTE} >/dev/null 2>&1; '
                  f'trap "docker stop -t 2 {AGENTE} >/dev/null 2>&1; exit 0" INT TERM; '
                  f'{docker_run} & wait $!; '
                  f'docker stop -t 2 {AGENTE} >/dev/null 2>&1')
        acciones.append(ExecuteProcess(
            cmd=['bash', '-c', script], name='micro_ros_agent', output='screen',
            sigterm_timeout='8'))
    if a['esp32'] == 'true':
        topicos += TOPICOS_ESP32

    # --- CapturyLive (mano izquierda por defecto) ---
    if a['captury'] == 'true':
        acciones.append(Node(
            package='captury_bridge', executable='bridge_node',
            name='captury_bridge', output='screen',
            parameters=[{'host': a['captury_host'], 'port': 2101,
                         'mano': a['mano'], 'etiquetas': False}]))
        topicos += TOPICOS_CAPTURY

    # --- Camara + MediaPipe (smoothing 0: queremos el dato crudo) ---
    if a['mediapipe'] == 'true':
        acciones.append(Node(
            package='mano_mediapipe', executable='mediapipe_node',
            name='mano_mediapipe', output='screen',
            parameters=[{
                'camera': int(a['camara']),
                'hand': a['mano_mp'] or ('Left' if a['mano'] == 'left' else 'Right'),
                'show_image': a['show_image'] == 'true',
                'smoothing': 0.0,
            }]))
        topicos += TOPICOS_MEDIAPIPE

    # --- RViz (solo para mirar; necesita Captury: dibuja /mano/dedos) ---
    if a['rviz'] == 'true' and a['captury'] == 'true':
        rviz_cfg = os.path.join(get_package_share_directory('captury_bridge'),
                                'config', 'captury.rviz')
        acciones.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                             arguments=['-d', rviz_cfg]))

    # --- rosbag ---
    if not topicos:
        return [LogInfo(msg='No hay nada que grabar (todas las fuentes apagadas)')]
    carpeta = os.path.expanduser(a['carpeta'])
    os.makedirs(carpeta, exist_ok=True)
    salida = os.path.join(carpeta, f"{a['nombre']}_{datetime.now():%Y%m%d_%H%M%S}")
    acciones.append(LogInfo(msg=f'Grabando en {salida}: {" ".join(topicos)}'))

    # --- Test para MATLAB: mide las falanges y exporta al terminar ---
    if a['exportar'] == 'true':
        acciones.append(Node(
            package='exo_registro', executable='extractor', name='extractor',
            output='screen',
            parameters=[{'carpeta': a['tests'], 'bag': salida}]))
    acciones.append(ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', salida, *topicos],
        name='rosbag', output='screen'))

    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('nombre', default_value='prueba',
                              description='Nombre de la prueba (va en el nombre del bag)'),
        DeclareLaunchArgument('carpeta', default_value='~/exo_bags',
                              description='Donde se guardan los bags'),
        DeclareLaunchArgument('esp32', default_value='true',
                              description='Grabar /esp32/sensores'),
        DeclareLaunchArgument('agente', default_value='true',
                              description='Arrancar el micro-ROS agent (Docker)'),
        DeclareLaunchArgument('transporte', default_value='serial',
                              description='serial (cable) o udp (WiFi); igual que en el .ino'),
        DeclareLaunchArgument('dev', default_value='/dev/ttyUSB0',
                              description='Puerto del ESP32 en modo serial'),
        DeclareLaunchArgument('captury', default_value='true'),
        DeclareLaunchArgument('captury_host', default_value='192.168.4.1'),
        DeclareLaunchArgument('mano', default_value='left', description='left o right'),
        DeclareLaunchArgument('mediapipe', default_value='false',
                              description='Camara + MediaPipe (apagado por ahora)'),
        DeclareLaunchArgument('mano_mp', default_value='',
                              description='Mano que busca MediaPipe (Left/Right); vacio = la '
                              'misma que mano. Si la camara ve el dorso, sale al reves'),
        DeclareLaunchArgument('camara', default_value='0'),
        DeclareLaunchArgument('show_image', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Abrir RViz para ver la mano mientras graba'),
        DeclareLaunchArgument('exportar', default_value='true',
                              description='Exportar el test para MATLAB al terminar'),
        DeclareLaunchArgument('tests', default_value='',
                              description='Carpeta de los tests (vacio = matlab/tests)'),
        OpaqueFunction(function=arrancar),
    ])
