"""Nodo ROS 2: convierte el % de flexion de cada dedo en angulos de articulacion.

Entrada:  /esp32/dedos    (std_msgs/Float32MultiArray, 5 valores 0-100)
          orden: pulgar, indice, medio, anular, menique
Salida:   /esp32/angulos  (sensor_msgs/JointState, 15 angulos en GRADOS)
          mismos nombres que /mano_mp/angulos
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import JointState

FINGERS = ['thumb', 'index', 'middle', 'ring', 'pinky']
JOINTS = {
    'thumb':  ['cmc', 'mcp', 'ip'],
    'index':  ['mcp', 'pip', 'dip'],
    'middle': ['mcp', 'pip', 'dip'],
    'ring':   ['mcp', 'pip', 'dip'],
    'pinky':  ['mcp', 'pip', 'dip'],
}
NAMES = [f'{f}_{j}' for f in FINGERS for j in JOINTS[f]]

# Mismas tablas que el script de MediaPipe (grados)
MAX_FLEXION = {   # 100 %
    'thumb':  [40, 60, 80],
    'index':  [90, 105, 80],
    'middle': [90, 105, 80],
    'ring':   [90, 105, 80],
    'pinky':  [90, 105, 80],
}
MIN_FLEXION = {   # 0 %
    'thumb':  [0, 0, 0],
    'index':  [0, 0, 0],
    'middle': [0, 0, 0],
    'ring':   [0, 0, 0],
    'pinky':  [0, 0, 0],
}


class PorcentajeAAngulos(Node):
    def __init__(self):
        super().__init__('porcentaje_a_angulos')
        # best effort: el ESP32 publica asi
        self.sub = self.create_subscription(
            Float32MultiArray, 'esp32/dedos', self.on_dedos, qos_profile_sensor_data)
        self.pub = self.create_publisher(JointState, 'esp32/angulos', 10)
        self.get_logger().info('Convirtiendo /esp32/dedos (%) -> /esp32/angulos (grados)')

    def on_dedos(self, msg):
        if len(msg.data) < len(FINGERS):
            self.get_logger().warn(
                f'Llegaron {len(msg.data)} valores, se esperaban {len(FINGERS)}',
                throttle_duration_sec=2.0)
            return

        posiciones = []
        for i, dedo in enumerate(FINGERS):
            c = min(max(float(msg.data[i]), 0.0), 100.0) / 100.0
            for lo, hi in zip(MIN_FLEXION[dedo], MAX_FLEXION[dedo]):
                posiciones.append(lo + c * (hi - lo))

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = NAMES
        out.position = posiciones
        self.pub.publish(out)


def main():
    rclpy.init()
    node = None
    try:
        node = PorcentajeAAngulos()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
