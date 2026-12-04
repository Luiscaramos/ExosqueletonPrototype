import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from visualization_msgs.msg import Marker, MarkerArray
from remotecaptury import RemoteCaptury


def captury_a_ros(t):
    """Captury (Y arriba, mm) -> ROS (Z arriba, m)."""
    x, y, z = t
    return (z / 1000, x / 1000, y / 1000)


class CapturyBridge(Node):
    def __init__(self):
        super().__init__('captury_bridge')

        self.declare_parameter('host', '10.130.5.164')
        self.declare_parameter('port', 2101)
        self.declare_parameter('hand_joint', 49)
        self.declare_parameter('finger_first', 50)
        self.declare_parameter('finger_last', 70)

        self.host = self.get_parameter('host').value
        self.port = self.get_parameter('port').value
        self.hand_joint = self.get_parameter('hand_joint').value
        self.fingers = range(self.get_parameter('finger_first').value,
                             self.get_parameter('finger_last').value + 1)
        # Orden fijo: [muñeca, dedos...]
        self.joints = [self.hand_joint, *self.fingers]

        self.pub_mano = self.create_publisher(PointStamped, 'mano/posicion', 10)
        self.pub_dedos = self.create_publisher(MarkerArray, 'mano/dedos', 10)
        self.pub_art = self.create_publisher(PoseArray, 'mano/articulaciones', 10)

        self.get_logger().info(f'Orden en /mano/articulaciones: {self.joints}')

        self.rc = None
        self.conectar()

    def conectar(self):
        """Intenta conectarse a CapturyLive hasta lograrlo."""
        while rclpy.ok():
            rc = RemoteCaptury()
            if rc.connect(self.host, self.port):
                self.rc = rc
                self.rc.register_pose_callback(self.on_pose)
                self.rc.start_streaming()
                self.get_logger().info(f'Conectado a CapturyLive en {self.host}:{self.port}')
                return
            self.get_logger().warn(
                f'No se pudo conectar a {self.host}:{self.port}. '
                'Revisa que CapturyLive este abierto. Reintentando en 2 s...')
            time.sleep(2)

    def on_pose(self, actor_id, pose):
        t = pose['transforms']
        stamp = self.get_clock().now().to_msg()
        self.publicar_mano(t, stamp)
        self.publicar_dedos(t, stamp)
        self.publicar_articulaciones(t, stamp)

    def publicar_mano(self, t, stamp):
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'captury'
        msg.point.x, msg.point.y, msg.point.z = captury_a_ros(t[self.hand_joint]['translation'])
        self.pub_mano.publish(msg)

    def publicar_articulaciones(self, t, stamp):
        msg = PoseArray()
        msg.header.stamp = stamp
        msg.header.frame_id = 'captury'
        for i in self.joints:
            p = Pose()
            p.position.x, p.position.y, p.position.z = captury_a_ros(t[i]['translation'])
            p.orientation.w = 1.0
            msg.poses.append(p)
        self.pub_art.publish(msg)

    def nuevo_marker(self, i, tipo, ns, pos, stamp):
        m = Marker()
        m.header.frame_id = 'captury'
        m.header.stamp = stamp
        m.ns = ns
        m.id = i
        m.type = tipo
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
        m.pose.orientation.w = 1.0
        m.color.a = 1.0
        return m

    def publicar_dedos(self, t, stamp):
        arr = MarkerArray()
        for i in self.joints:
            pos = captury_a_ros(t[i]['translation'])

            bola = self.nuevo_marker(i, Marker.SPHERE, 'bolas', pos, stamp)
            bola.scale.x = bola.scale.y = bola.scale.z = 0.03
            bola.color.r, bola.color.g = 1.0, 0.5

            num = self.nuevo_marker(i, Marker.TEXT_VIEW_FACING, 'numeros',
                                    (pos[0], pos[1], pos[2] + 0.04), stamp)
            num.text = str(i)
            num.scale.z = 0.03
            num.color.r = num.color.g = num.color.b = 1.0

            arr.markers += [bola, num]
        self.pub_dedos.publish(arr)

    def destroy_node(self):
        if self.rc is not None:
            self.rc.stop_streaming()
            self.rc.disconnect()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = CapturyBridge()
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
