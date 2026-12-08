"""Nodo ROS 2: angulos de las articulaciones de la mano con MediaPipe.

Publica /mano_mp/angulos (sensor_msgs/JointState), en GRADOS:
    0 = articulacion recta, mas grande = mas doblada.
Publica /mano_mp/landmarks (geometry_msgs/PoseArray): los 21 puntos crudos
    de MediaPipe (world landmarks, metros, origen ~centro de la mano), en el
    orden de MediaPipe (0 = muneca ... 20 = punta del menique). Sin suavizado.
    Sirve para recalcular angulos despues, desde un rosbag.

Tiempo: header.stamp = instante en que el driver de la camara (V4L2) recibio
el frame, pasado al reloj del PC; el mismo reloj que Captury y el ESP32. Si
la camara no da esa hora se usa la de llegada del frame al nodo (mas tardia).
En los dos casos falta el retardo interno de la camara (exposicion + lectura
del sensor), que es casi constante: se puede estimar despues contra Captury.
"""
import os
import time
import urllib.request

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose, PoseArray

MODEL_URL = ('https://storage.googleapis.com/mediapipe-models/hand_landmarker/'
             'hand_landmarker/float16/1/hand_landmarker.task')
MODEL_PATH = os.path.expanduser('~/hand_landmarker.task')

# Cadenas de landmarks de MediaPipe: muneca -> base -> ... -> punta
FINGERS = {
    'thumb':  [0, 1, 2, 3, 4],
    'index':  [0, 5, 6, 7, 8],
    'middle': [0, 9, 10, 11, 12],
    'ring':   [0, 13, 14, 15, 16],
    'pinky':  [0, 17, 18, 19, 20],
}
JOINTS = {
    'thumb':  ['cmc', 'mcp', 'ip'],
    'index':  ['mcp', 'pip', 'dip'],
    'middle': ['mcp', 'pip', 'dip'],
    'ring':   ['mcp', 'pip', 'dip'],
    'pinky':  ['mcp', 'pip', 'dip'],
}
NAMES = [f'{f}_{j}' for f in FINGERS for j in JOINTS[f]]  # 15 nombres

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
    (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17),
]


def bend_angle(a, b, c):
    """Angulo de flexion (grados) en b: 0 = recto."""
    v1, v2 = b - a, c - b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    cos = np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)
    return float(np.degrees(np.arccos(cos)))


def joint_angles(landmarks):
    """15 angulos en el orden de NAMES."""
    pts = np.array([[lm.x, lm.y, lm.z] for lm in landmarks], dtype=np.float64)
    out = []
    for idx in FINGERS.values():
        p = [pts[i] for i in idx]
        out += [bend_angle(p[0], p[1], p[2]),
                bend_angle(p[1], p[2], p[3]),
                bend_angle(p[2], p[3], p[4])]
    return np.array(out)


class ManoMediaPipe(Node):
    def __init__(self):
        super().__init__('mano_mediapipe')
        self.declare_parameter('camera', 0)
        self.declare_parameter('hand', 'Right')
        self.declare_parameter('smoothing', 0.5)   # 0 = sin suavizado
        self.declare_parameter('rate', 30.0)       # Hz
        self.declare_parameter('show_image', True)

        self.hand = self.get_parameter('hand').value
        self.smoothing = float(np.clip(self.get_parameter('smoothing').value, 0.0, 0.95))
        self.show = self.get_parameter('show_image').value

        self.pub = self.create_publisher(JointState, 'mano_mp/angulos', 10)
        self.pub_lm = self.create_publisher(PoseArray, 'mano_mp/landmarks', 10)

        if not os.path.exists(MODEL_PATH):
            self.get_logger().info('Descargando modelo hand_landmarker.task ...')
            urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)

        options = vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=2,
            min_hand_detection_confidence=0.6,
            min_hand_presence_confidence=0.6,
            min_tracking_confidence=0.6,
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)

        cam = self.get_parameter('camera').value
        self.cap = cv2.VideoCapture(cam)
        if not self.cap.isOpened():
            self.get_logger().error(f'No se pudo abrir la camara {cam}')
        # Cola de 1 frame: si MediaPipe va mas lento que la camara se pierden
        # frames en vez de procesar frames viejos
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self.hora_driver = None    # True = stamp con la hora del driver
        self.edades_ms = []        # edad de los frames (para el resumen periodico)
        self.frames = 0
        self.detecciones = 0

        self.prev = None
        self.t0 = time.monotonic()
        self.last_ts = -1
        rate = max(float(self.get_parameter('rate').value), 1.0)
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(10.0, self.resumen_tiempo)
        self.get_logger().info(f'Publicando angulos de la mano {self.hand} en /mano_mp/angulos')

    def hora_captura(self):
        """Hora del frame recien leido, en nanosegundos del reloj del PC."""
        ahora_ns = time.time_ns()
        # V4L2: hora del frame en el reloj monotonico del PC (ms)
        edad_s = time.monotonic() - self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        ok = 0.0 <= edad_s <= 1.0
        if ok != self.hora_driver:
            self.hora_driver = ok
            if ok:
                self.get_logger().info('Stamp = hora del driver de la camara. '
                                       f'Edad del frame: {edad_s * 1000:.1f} ms')
            else:
                self.get_logger().warn('La camara no da una hora valida (edad '
                                       f'{edad_s:.3f} s): uso la hora de llegada')
        if not ok:
            return ahora_ns
        self.edades_ms.append(edad_s * 1000.0)
        return ahora_ns - int(edad_s * 1e9)

    def resumen_tiempo(self):
        """Cada 10 s: frames por segundo, detecciones y edad de los frames."""
        e, self.edades_ms = self.edades_ms, []
        n, d, self.frames, self.detecciones = self.frames, self.detecciones, 0, 0
        if not n:
            return
        edad = (f'edad media {sum(e) / len(e):.1f} ms (min {min(e):.1f}, max {max(e):.1f})'
                if e else 'sin hora del driver')
        self.get_logger().info(f'MediaPipe: {n / 10.0:.0f} frames/s | mano {self.hand} '
                               f'en {100.0 * d / n:.0f} % | {edad}')

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Sin imagen de la camara', throttle_duration_sec=2.0)
            return

        # Hora de captura del frame (no de fin de procesamiento): asi se alinea
        # mejor con el ESP32 y Captury en el rosbag
        stamp = Time(nanoseconds=self.hora_captura()).to_msg()
        self.frames += 1

        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        ts = max(int((time.monotonic() - self.t0) * 1000), self.last_ts + 1)
        self.last_ts = ts
        result = self.landmarker.detect_for_video(image, ts)

        for i, world in enumerate(result.hand_world_landmarks):
            if result.handedness[i][0].category_name != self.hand:
                continue
            self.detecciones += 1
            lm_msg = PoseArray()
            lm_msg.header.stamp = stamp
            lm_msg.header.frame_id = 'mano_mp'
            for lm in world:
                p = Pose()
                p.position.x, p.position.y, p.position.z = float(lm.x), float(lm.y), float(lm.z)
                p.orientation.w = 1.0
                lm_msg.poses.append(p)
            self.pub_lm.publish(lm_msg)

            ang = joint_angles(world)
            if self.prev is not None:
                ang = self.smoothing * self.prev + (1 - self.smoothing) * ang
            self.prev = ang

            msg = JointState()
            msg.header.stamp = stamp
            msg.name = NAMES
            msg.position = ang.tolist()
            self.pub.publish(msg)

            if self.show:
                h, w = frame.shape[:2]
                pts = [(int(lm.x * w), int(lm.y * h)) for lm in result.hand_landmarks[i]]
                for a, b in HAND_CONNECTIONS:
                    cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2)
                for p in pts:
                    cv2.circle(frame, p, 4, (0, 0, 255), -1)
            break

        if self.show:
            cv2.imshow('Mano MediaPipe', frame)
            cv2.waitKey(1)

    def destroy_node(self):
        self.landmarker.close()
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = ManoMediaPipe()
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
