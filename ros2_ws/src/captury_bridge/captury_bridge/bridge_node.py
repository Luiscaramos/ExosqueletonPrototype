"""Puente CapturyLive -> ROS 2 para UNA mano (por defecto la izquierda).

Necesita remotecaptury PARCHEADO (third_party/remotecaptury, version
1.1.0+exo1), que expone el esqueleto: nombre, padre y tipo de hueso de cada
articulacion. Sin el parche cae a los indices fijos hand_joint/finger_*.

Publica (todo en el frame 'captury': X adelante, Y izquierda, Z arriba, metros):
  /mano/articulaciones  PoseArray   muneca + articulaciones de la mano
                                    (posicion + orientacion), orden en el log
  /mano/angulos         JointState  flexion en GRADOS en cada articulacion
                                    (0 = recta), misma formula que MediaPipe
  /mano/posicion        PointStamped muneca
  /mano/dedos           MarkerArray  esferas, numeros, huesos y longitudes (RViz)
  /mano/nombres         String       nombre de cada pose de /mano/articulaciones,
                                     en su orden, separados por comas (wrist,
                                     thumb_cmc, ..., index_tip, ...). Una vez.

Escucha /mano/falanges (JointState, lo publica exo_registro/extractor): la
longitud medida de cada falange (position, mm), con el nombre de la
articulacion donde empieza. Si llega, se dibuja en RViz junto a cada hueso.

Tiempo: header.stamp = instante en que Captury CAPTURO la pose, convertido al
reloj del PC (sincronizacion de RemoteCaptury), igual que los tiempos del
ESP32. Si la sincronizacion no es valida se usa la hora de llegada.
"""
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import Point, PointStamped, Pose, PoseArray
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray
from remotecaptury import RemoteCaptury

# CapturyBoneType (captury/PublicStructs.h)
MUNECA = {'left': 8, 'right': 36}
# Desplazamiento desde la muneca -> nombre estilo MediaPipe de la articulacion
# (None = punta del dedo, no tiene angulo). Pulgar: META, PROX, DIST, END;
# demas dedos: META, PROX, MEDIAL, DIST, END.
NOMBRES_MP = {
    1: 'thumb_cmc', 2: 'thumb_mcp', 3: 'thumb_ip', 4: None,
    5: 'index_cmc', 6: 'index_mcp', 7: 'index_pip', 8: 'index_dip', 9: None,
    10: 'middle_cmc', 11: 'middle_mcp', 12: 'middle_pip', 13: 'middle_dip', 14: None,
    15: 'ring_cmc', 16: 'ring_mcp', 17: 'ring_pip', 18: 'ring_dip', 19: None,
    20: 'pinky_cmc', 21: 'pinky_mcp', 22: 'pinky_pip', 23: 'pinky_dip', 24: None,
}
LADO_TXT = {'left': ('left', 'izq', 'l_', '_l'), 'right': ('right', 'der', 'r_', '_r')}

# "Latched": quien se suscriba despues recibe igual el ultimo mensaje
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Captury (Y arriba) -> ROS (Z arriba): (x, y, z) -> (z, x, y). Es una rotacion.
P = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def a_ros(t):
    """Posicion Captury (mm) -> ROS (m)."""
    return P @ np.asarray(t, dtype=float) / 1000.0


def euler_a_quat_ros(e):
    """Euler XYZ de Captury (grados; R = Rz*Ry*Rx) -> cuaternion (x,y,z,w) en ROS."""
    rx, ry, rz = np.radians(e)
    cx, sx, cy, sy, cz, sz = (math.cos(rx), math.sin(rx), math.cos(ry),
                              math.sin(ry), math.cos(rz), math.sin(rz))
    rot = np.array([
        [cz * cy, cz * sy * sx - cx * sz, sz * sx + cz * cx * sy],
        [cy * sz, cz * cx + sz * sy * sx, cx * sz * sy - cz * sx],
        [-sy, cy * sx, cy * cx]])
    m = P @ rot @ P.T
    w = math.sqrt(max(0.0, 1.0 + m[0, 0] + m[1, 1] + m[2, 2])) / 2.0
    x = math.sqrt(max(0.0, 1.0 + m[0, 0] - m[1, 1] - m[2, 2])) / 2.0
    y = math.sqrt(max(0.0, 1.0 - m[0, 0] + m[1, 1] - m[2, 2])) / 2.0
    z = math.sqrt(max(0.0, 1.0 - m[0, 0] - m[1, 1] + m[2, 2])) / 2.0
    x = math.copysign(x, m[2, 1] - m[1, 2])
    y = math.copysign(y, m[0, 2] - m[2, 0])
    z = math.copysign(z, m[1, 0] - m[0, 1])
    return x, y, z, w


def angulo_flexion(a, b, c):
    """Angulo de flexion (grados) en b entre los huesos a->b y b->c: 0 = recto."""
    v1, v2 = b - a, c - b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return float('nan')
    return math.degrees(math.acos(float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))))


class Mano:
    """Que articulaciones forman la mano y como se calculan sus angulos."""

    def __init__(self, indices, nombres, padres, metodo):
        self.indices = indices            # [muneca, ...] indices en la pose
        self.nombres = nombres            # nombre por indice (dict)
        self.padres = padres              # padre por indice (dict), -1 = raiz
        self.metodo = metodo
        hijos = {i: [j for j in indices if padres.get(j) == i] for i in indices}
        # Angulo en j: padre(j) -> j -> unico hijo(j)
        self.angulos = [(nombres[j], padres[j], j, hijos[j][0]) for j in indices[1:]
                        if len(hijos[j]) == 1 and padres.get(j, -1) >= 0
                        and nombres.get(j) is not None]


class CapturyBridge(Node):
    def __init__(self):
        super().__init__('captury_bridge')

        self.declare_parameter('host', '192.168.4.1')
        self.declare_parameter('port', 2101)
        self.declare_parameter('mano', 'left')          # left | right
        self.declare_parameter('actor', -1)             # -1 = el primero que aparezca
        self.declare_parameter('etiquetas', True)       # numeros en RViz
        self.declare_parameter('log_captury', False)    # mensajes internos de la libreria
        # Respaldo si el esqueleto no se puede leer (remotecaptury sin parche)
        self.declare_parameter('hand_joint', 49)
        self.declare_parameter('finger_first', 50)
        self.declare_parameter('finger_last', 70)

        g = self.get_parameter
        self.host, self.port = g('host').value, g('port').value
        self.lado = g('mano').value.lower()
        if self.lado not in MUNECA:
            raise ValueError("parametro 'mano' debe ser left o right")
        self.actor_pedido = g('actor').value
        self.etiquetas = g('etiquetas').value
        self.log_captury = g('log_captury').value
        self.respaldo = [g('hand_joint').value,
                         *range(g('finger_first').value, g('finger_last').value + 1)]

        self.pub_art = self.create_publisher(PoseArray, 'mano/articulaciones', 10)
        self.pub_ang = self.create_publisher(JointState, 'mano/angulos', 10)
        self.pub_mano = self.create_publisher(PointStamped, 'mano/posicion', 10)
        self.pub_vis = self.create_publisher(MarkerArray, 'mano/dedos', 10)
        self.pub_nom = self.create_publisher(String, 'mano/nombres', LATCH)
        self.falanges = {}         # articulacion -> longitud medida (mm)
        self.create_subscription(JointState, 'mano/falanges', self.on_falanges, LATCH)

        self.lock = threading.Lock()
        self.esqueletos = {}       # actor_id -> (padres, Mano)
        self.sync_ok = None
        self.edades_ms = []        # edad de las poses (para el resumen periodico)
        self.rc = None
        self.conectar()
        self.create_timer(1.0, self.leer_esqueletos)
        self.create_timer(10.0, self.resumen_tiempo)

    # ------------------------------------------------------------------ conexion
    def conectar(self):
        """Intenta conectarse a CapturyLive hasta lograrlo."""
        # rc.connect() se queda esperando sin decir nada si no hay red:
        # este mensaje deja claro en que esta el nodo.
        self.get_logger().info(f'Conectando a CapturyLive en {self.host}:{self.port}...')
        while rclpy.ok():
            rc = RemoteCaptury()
            if rc.connect(self.host, self.port):
                self.rc = rc
                if not self.log_captury and hasattr(rc, 'enablePrintf'):
                    rc.enablePrintf(0)   # la sincronizacion imprime varias lineas/s
                self.rc.start_time_synchronization_loop()
                self.rc.register_pose_callback(self.on_pose)
                self.rc.start_streaming()
                self.get_logger().info(f'Conectado a CapturyLive en {self.host}:{self.port}')
                return
            self.get_logger().warn(
                f'No se pudo conectar a {self.host}:{self.port}. '
                'Revisa que CapturyLive este abierto. Reintentando en 2 s...')
            time.sleep(2)

    # ---------------------------------------------------------------- esqueleto
    def leer_esqueletos(self):
        """Timer (hilo de ROS): lee el esqueleto de cada actor nuevo una sola vez."""
        actores = self.rc.get_actors() or []
        for a in actores:
            aid = a['id']
            if aid in self.esqueletos:
                continue
            if self.actor_pedido >= 0 and aid != self.actor_pedido:
                continue
            mano = self.elegir_mano(a)
            with self.lock:
                self.esqueletos[aid] = mano
            self.imprimir_esqueleto(a, mano)
            self.pub_nom.publish(String(data=','.join(self.nombres_poses(mano))))

    def nombres_poses(self, mano):
        """Nombre de cada pose de /mano/articulaciones, en el mismo orden."""
        out = []
        for k, i in enumerate(mano.indices):
            n = mano.nombres.get(i)
            if k == 0:
                n = 'wrist'
            elif n is None:      # punta del dedo: toma el dedo de su padre
                padre = mano.nombres.get(mano.padres.get(i)) or ''
                n = padre.split('_')[0] + '_tip' if '_' in padre else str(i)
            out.append(n)
        return out

    def on_falanges(self, msg):
        """Longitudes medidas por el extractor (una sola vez por test)."""
        with self.lock:
            self.falanges = dict(zip(msg.name, msg.position))
        self.get_logger().info(f'Recibidas {len(msg.name)} longitudes de falanges: '
                               'se muestran en RViz')

    def elegir_mano(self, actor):
        joints = actor.get('joints')
        if not joints:   # remotecaptury sin parche
            n = {i: str(i) for i in self.respaldo}
            p = {i: (self.respaldo[0] if i != self.respaldo[0] else -1) for i in self.respaldo}
            return Mano(self.respaldo, n, p, 'RESPALDO: indices fijos, sin esqueleto (instala '
                        'third_party/remotecaptury)')

        padres = {i: j['parent'] for i, j in enumerate(joints)}
        tipos = {i: j['boneType'] for i, j in enumerate(joints)}
        nombres_cap = {i: j['name'] for i, j in enumerate(joints)}

        # 1) por tipo de hueso
        muneca = next((i for i, t in tipos.items() if t == MUNECA[self.lado]), None)
        metodo = 'boneType'
        # 2) por nombre
        if muneca is None:
            metodo = 'nombre'
            for i, nm in nombres_cap.items():
                s = nm.lower()
                if any(k in s for k in LADO_TXT[self.lado]) and ('wrist' in s or 'hand' in s):
                    muneca = i
                    break
        if muneca is None:
            n = {i: nombres_cap.get(i, str(i)) for i in self.respaldo}
            return Mano(self.respaldo, n, padres, 'RESPALDO: no se encontro la muneca '
                        f'{self.lado}; indices fijos')

        # Mano = muneca + todos sus descendientes
        def desciende_de_muneca(i):
            p, pasos = padres.get(i, -1), 0
            while p >= 0 and pasos < len(padres):
                if p == muneca:
                    return True
                p, pasos = padres.get(p, -1), pasos + 1
            return False
        indices = [muneca] + [i for i in sorted(padres) if desciende_de_muneca(i)]

        # Nombres de angulos: estilo MediaPipe si hay tipos, si no el de Captury
        nombres = {}
        for i in indices:
            off = tipos[i] - MUNECA[self.lado]
            if tipos[i] >= 0 and 0 < off <= 24:
                nombres[i] = NOMBRES_MP[off]
            else:
                nombres[i] = nombres_cap[i]
        return Mano(indices, nombres, padres, metodo)

    def imprimir_esqueleto(self, actor, mano):
        log = self.get_logger()
        joints = actor.get('joints') or []
        log.info(f"Actor {actor['id']} '{actor.get('name', '')}': "
                 f"{actor.get('numJoints')} articulaciones. Mano {self.lado} por {mano.metodo}")
        if joints:
            lin = ['idx  padre tipo  mano  nombre']
            for i, j in enumerate(joints):
                lin.append(f"{i:3d}  {j['parent']:5d} {j['boneType']:4d}  "
                           f"{'  * ' if i in mano.indices else '    '}  {j['name']}")
            log.info('Esqueleto:\n' + '\n'.join(lin))
        log.info(f'Orden en /mano/articulaciones: {mano.indices}')
        log.info('Angulos en /mano/angulos: ' + ', '.join(a[0] for a in mano.angulos))

    # -------------------------------------------------------------------- tiempo
    def hora_captura(self, ts_captury_us):
        """Tiempo de captura (us, reloj de Captury) -> nanosegundos del reloj del PC."""
        ahora_local_ns = time.time_ns()
        try:
            edad_us = int(self.rc.get_time()) - int(ts_captury_us)
        except Exception:
            edad_us = None
        ok = edad_us is not None and -50_000 <= edad_us <= 2_000_000
        if ok != self.sync_ok:
            self.sync_ok = ok
            if ok:
                self.get_logger().info(f'Reloj de Captury sincronizado. Edad de la pose: '
                                       f'{edad_us / 1000:.1f} ms')
            else:
                self.get_logger().warn(f'Tiempo de Captury no valido (edad {edad_us} us): '
                                       'uso la hora de llegada')
        if ok:
            self.edades_ms.append(edad_us / 1000.0)
        return ahora_local_ns - edad_us * 1000 if ok else ahora_local_ns

    def resumen_tiempo(self):
        """Cada 10 s: diferencia de reloj con Captury y edad de las poses."""
        e, self.edades_ms = self.edades_ms, []
        if not e:
            return
        try:
            dif_s = (int(self.rc.get_time()) - time.time_ns() // 1000) / 1e6
        except Exception:
            dif_s = float('nan')
        self.get_logger().info(
            f'Captury: {len(e) / 10.0:.0f} poses/s | edad media {sum(e) / len(e):.1f} ms '
            f'(min {min(e):.1f}, max {max(e):.1f}) | reloj Captury - PC = {dif_s:+.3f} s')

    # --------------------------------------------------------------------- poses
    def on_pose(self, actor_id, pose):
        """Hilo de RemoteCaptury: llega una pose nueva."""
        with self.lock:
            mano = self.esqueletos.get(actor_id)
        if mano is None:
            return          # esqueleto aun no leido, o actor no pedido
        t = pose['transforms']
        if max(mano.indices) >= len(t):
            self.get_logger().warn('La pose tiene menos articulaciones que el esqueleto',
                                   throttle_duration_sec=5.0)
            return

        ns = self.hora_captura(pose['timestamp'])
        stamp = Time(nanoseconds=ns).to_msg()
        pos = {i: a_ros(t[i]['translation']) for i in mano.indices}

        # Articulaciones
        arr = PoseArray()
        arr.header.stamp, arr.header.frame_id = stamp, 'captury'
        for i in mano.indices:
            p = Pose()
            p.position.x, p.position.y, p.position.z = map(float, pos[i])
            (p.orientation.x, p.orientation.y,
             p.orientation.z, p.orientation.w) = euler_a_quat_ros(t[i]['rotation'])
            arr.poses.append(p)
        self.pub_art.publish(arr)

        # Angulos
        js = JointState()
        js.header.stamp = stamp
        js.name = [a[0] for a in mano.angulos]
        js.position = [angulo_flexion(pos[p], pos[j], pos[c]) for _, p, j, c in mano.angulos]
        self.pub_ang.publish(js)

        # Muneca
        pm = PointStamped()
        pm.header.stamp, pm.header.frame_id = stamp, 'captury'
        pm.point.x, pm.point.y, pm.point.z = map(float, pos[mano.indices[0]])
        self.pub_mano.publish(pm)

        self.publicar_visual(mano, pos, stamp)

    def publicar_visual(self, mano, pos, stamp):
        arr = MarkerArray()

        bolas = Marker()
        bolas.header.stamp, bolas.header.frame_id = stamp, 'captury'
        bolas.ns, bolas.id, bolas.type = 'bolas', 0, Marker.SPHERE_LIST
        bolas.scale.x = bolas.scale.y = bolas.scale.z = 0.012
        bolas.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0)
        bolas.pose.orientation.w = 1.0
        bolas.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in pos.values()]
        arr.markers.append(bolas)

        huesos = Marker()
        huesos.header.stamp, huesos.header.frame_id = stamp, 'captury'
        huesos.ns, huesos.id, huesos.type = 'huesos', 0, Marker.LINE_LIST
        huesos.scale.x = 0.004
        huesos.color = ColorRGBA(r=0.9, g=0.9, b=0.9, a=1.0)
        huesos.pose.orientation.w = 1.0
        for i in mano.indices[1:]:
            p = mano.padres.get(i, -1)
            if p in pos:
                for v in (pos[p], pos[i]):
                    huesos.points.append(Point(x=float(v[0]), y=float(v[1]), z=float(v[2])))
        arr.markers.append(huesos)

        # Longitud medida (mm) junto al centro de cada hueso
        with self.lock:
            falanges = dict(self.falanges)
        for nombre, _, j, c in mano.angulos:
            if nombre not in falanges:
                continue
            v = (pos[j] + pos[c]) / 2.0
            m = Marker()
            m.header.stamp, m.header.frame_id = stamp, 'captury'
            m.ns, m.id, m.type = 'longitudes', j, Marker.TEXT_VIEW_FACING
            m.pose.position.x, m.pose.position.y = float(v[0]), float(v[1])
            m.pose.position.z = float(v[2]) + 0.008
            m.pose.orientation.w = 1.0
            m.text = f'{falanges[nombre]:.1f}'
            m.scale.z = 0.008
            m.color = ColorRGBA(r=0.3, g=1.0, b=1.0, a=1.0)
            arr.markers.append(m)

        if self.etiquetas:
            for i in mano.indices:
                v = pos[i]
                m = Marker()
                m.header.stamp, m.header.frame_id = stamp, 'captury'
                m.ns, m.id, m.type = 'numeros', i, Marker.TEXT_VIEW_FACING
                m.pose.position.x, m.pose.position.y = float(v[0]), float(v[1])
                m.pose.position.z = float(v[2]) + 0.015
                m.pose.orientation.w = 1.0
                m.text = str(i)
                m.scale.z = 0.01
                m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
                arr.markers.append(m)
        self.pub_vis.publish(arr)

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
