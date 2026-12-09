"""Nodo ROS 2: mide las falanges UNA vez y exporta un test para MATLAB.

Se usa solo mientras se calibra el modelo; despues no hace falta correrlo.
Funciona igual en vivo (junto al rosbag que se graba) o reproduciendo un
rosbag (`ros2 bag play`), porque solo escucha topicos.

Pasos:
  1. MEDIR. Con las primeras `muestras` poses de CapturyLive calcula la
     longitud de cada falange (distancia entre articulaciones). Captury no
     da un error de medida, asi que se estima aqui: longitud = mediana,
     error = desviacion estandar de la muestra. Se hace una sola vez y ese
     valor queda fijo para todo el test. Lo imprime y lo publica en
     /mano/falanges (captury_bridge lo dibuja en RViz).
  2. MUESTREAR. Terminada la medida guarda en memoria los datos de
     CapturyLive, MediaPipe y el ESP32.
  3. EXPORTAR. Al terminar (Ctrl+C, o `fin_sin_datos` segundos sin mensajes)
     escribe <carpeta>/test_<numero>.csv, el formato que lee
     matlab/finger_model.m:
        linea 1   12 longitudes (mm): indice, medio, anular, menique x
                  (proximal, media, distal)
        linea 2   nombres de las columnas
        linea 3+  una muestra por fila; NaN = esa muestra no trae ese dato
     Columnas:
        t          hora de la muestra (s, reloj del PC)
        finger     1 = indice, 2 = medio, 3 = anular, 4 = menique
        s          posicion del carro (mm)                    ESP32
        mcp, pip, dip            flexion (grados)             CapturyLive
        mp_mcp, mp_pip, mp_dip   flexion (grados)             MediaPipe
        t_current, current       hora (s) y corriente (mA)    ESP32
        speed, set_point         comando del motor y set point (mm)  ESP32

Escucha:
  /mano/nombres         String      nombre de cada pose de /mano/articulaciones
  /mano/articulaciones  PoseArray   posiciones (m)
  /mano/angulos         JointState  angulos de Captury (grados)
  /mano_mp/angulos      JointState  angulos de MediaPipe (grados)
  /esp32/sensores       Float64MultiArray
Publica:
  /mano/falanges        JointState  name = articulacion donde empieza el hueso
                                    (index_mcp = falange proximal, index_pip =
                                    media, index_dip = distal),
                                    position = longitud (mm),
                                    velocity = error (mm). Una sola vez.

Uso:
  ros2 run exo_registro extractor                                  # matlab/tests
  ros2 run exo_registro extractor --ros-args -p carpeta:=~/otra    # otra carpeta
  ros2 run exo_registro extractor --ros-args -p fin_sin_datos:=3.0 # con bag play
"""
import math
import os
import re
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

DEDOS = ['index', 'middle', 'ring', 'pinky']          # finger = 1, 2, 3, 4
ARTICULACIONES = ['mcp', 'pip', 'dip']
# Hueso = (articulacion donde empieza, articulacion donde termina, nombre)
HUESOS = [(f'{d}_{a}', f'{d}_{b}', n) for d in DEDOS
          for a, b, n in (('mcp', 'pip', 'proximal'), ('pip', 'dip', 'media'),
                          ('dip', 'tip', 'distal'))]
HUESOS += [('thumb_mcp', 'thumb_ip', 'proximal'), ('thumb_ip', 'thumb_tip', 'distal')]

COLUMNAS = ['t', 'finger', 's', 'mcp', 'pip', 'dip', 'mp_mcp', 'mp_pip', 'mp_dip',
            't_current', 'current', 'speed', 'set_point']
DECIMALES = {'t': 6, 'finger': 0, 's': 2, 't_current': 6, 'current': 3,
             'speed': 1, 'set_point': 1}                # las demas: 3
COL = {c: i for i, c in enumerate(COLUMNAS)}
NAN = float('nan')

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def carpeta_por_defecto():
    """<repositorio>/matlab/tests si el workspace esta dentro del repositorio."""
    try:
        repo = Path(get_package_share_directory('exo_registro')).parents[4]
        if (repo / 'matlab').is_dir():
            return repo / 'matlab' / 'tests'
    except Exception:
        pass
    return Path.home() / 'exo_tests'


def nombre_punta(nombre):
    """CapturyLive llama a las puntas '<Lado>Hand<Dedo>EE' (end effector) y el
    bridge las publica asi: se pasan a '<dedo>_tip'. Los demas nombres no cambian."""
    m = re.fullmatch(r'(?:Left|Right)Hand(Thumb|Index|Middle|Ring|Pinky)EE', nombre)
    return f'{m.group(1).lower()}_tip' if m else nombre


def segundos(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def texto(v, decimales):
    return 'NaN' if not math.isfinite(v) else f'{v:.{decimales}f}'


class Extractor(Node):
    def __init__(self):
        super().__init__('extractor')
        self.declare_parameter('carpeta', '')         # '' = matlab/tests del repositorio
        self.declare_parameter('numero', -1)          # -1 = el siguiente numero libre
        self.declare_parameter('muestras', 100)       # poses para medir las falanges
        self.declare_parameter('espera', 15.0)        # s sin poder medir -> sigue sin longitudes
        self.declare_parameter('fin_sin_datos', 0.0)  # s sin mensajes -> exporta y sale (0 = no)
        self.declare_parameter('bag', '')             # solo informativo: bag de este test

        g = self.get_parameter
        carpeta = g('carpeta').value
        self.carpeta = Path(carpeta).expanduser() if carpeta else carpeta_por_defecto()
        self.numero = g('numero').value
        self.muestras = max(int(g('muestras').value), 2)
        self.espera = float(g('espera').value)
        self.fin_sin_datos = float(g('fin_sin_datos').value)
        self.bag = g('bag').value

        self.nombres = None                 # nombre de cada pose de /mano/articulaciones
        self.muestra = []                   # longitudes de cada pose (medida)
        self.longitud = {}                  # articulacion -> (mm, error mm); fijo tras medir
        self.midiendo = True
        self.filas = []                     # muestras del test
        self.cuenta = {'captury': 0, 'mediapipe': 0, 'esp32': 0}
        self.inicio = time.monotonic()
        self.ultimo = None                  # ultimo mensaje recibido (monotonic)
        self.exportado = False
        self.aviso_reloj = False

        self.pub = self.create_publisher(JointState, 'mano/falanges', LATCH)
        self.create_subscription(String, 'mano/nombres', self.on_nombres, LATCH)
        self.create_subscription(PoseArray, 'mano/articulaciones', self.on_poses, 50)
        self.create_subscription(JointState, 'mano/angulos',
                                 lambda m: self.on_angulos(m, 'captury', 'mcp'), 50)
        self.create_subscription(JointState, 'mano_mp/angulos',
                                 lambda m: self.on_angulos(m, 'mediapipe', 'mp_mcp'), 50)
        self.create_subscription(Float64MultiArray, 'esp32/sensores', self.on_esp32,
                                 qos_profile_sensor_data)
        self.create_timer(1.0, self.vigilar)

        self.get_logger().info(
            f'Los tests se guardan en {self.carpeta}. Midiendo las falanges con '
            f'{self.muestras} poses de CapturyLive: deja la mano quieta y visible...')

    # -------------------------------------------------------------- 1. medir
    def on_nombres(self, msg):
        self.nombres = [nombre_punta(n) for n in msg.data.split(',')]

    def on_poses(self, msg):
        self.ultimo = time.monotonic()
        if not self.midiendo or self.nombres is None:
            return
        if len(msg.poses) != len(self.nombres):
            self.get_logger().warn(
                f'/mano/articulaciones trae {len(msg.poses)} poses y /mano/nombres '
                f'{len(self.nombres)} nombres: no se puede medir', throttle_duration_sec=5.0)
            return
        pos = {n: np.array([p.position.x, p.position.y, p.position.z])
               for n, p in zip(self.nombres, msg.poses)}
        self.muestra.append([
            float(np.linalg.norm(pos[b] - pos[a])) * 1000.0 if a in pos and b in pos else NAN
            for a, b, _ in HUESOS])
        if len(self.muestra) >= self.muestras:
            self.terminar_medida()

    def terminar_medida(self):
        """Fija las longitudes (si hay muestra), las publica y empieza a muestrear."""
        self.midiendo = False
        log = self.get_logger()
        if self.muestra:
            m = np.array(self.muestra)
            with np.errstate(all='ignore'):
                largo, error = np.nanmedian(m, axis=0), np.nanstd(m, axis=0)
            self.longitud = {a: (float(v), float(e))
                             for (a, _, _), v, e in zip(HUESOS, largo, error)
                             if math.isfinite(v)}
        if self.longitud:
            lin = [f'Falanges (mm), {len(self.muestra)} poses, longitud ± error:']
            for d in DEDOS + ['thumb']:
                partes = [f'{n} {self.longitud[a][0]:.1f} ± {self.longitud[a][1]:.1f}'
                          for a, _, n in HUESOS
                          if a.startswith(d + '_') and a in self.longitud]
                if partes:
                    lin.append(f'  {d:7s}' + '   '.join(partes))
            log.info('\n'.join(lin))
            peor = max(e for _, e in self.longitud.values())
            if peor > 1.0:
                log.warn(f'El error llega a {peor:.1f} mm: el esqueleto de Captury aun '
                         'esta cambiando (¿sigue escalando el actor?). La medida no se repite.')
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(self.longitud)
            js.position = [v for v, _ in self.longitud.values()]
            js.velocity = [e for _, e in self.longitud.values()]
            self.pub.publish(js)
        else:
            log.warn('NO se midieron las falanges (sin poses o sin nombres de CapturyLive): '
                     'el test llevara NaN en las longitudes.')
        faltan = [a for d in DEDOS for a in (f'{d}_{j}' for j in ARTICULACIONES)
                  if a not in self.longitud]
        if self.longitud and faltan:
            log.warn('Sin longitud para: ' + ', '.join(faltan))
        log.info('Medida terminada. Muestreando CapturyLive, MediaPipe y ESP32. '
                 'Ctrl+C para terminar y exportar.')

    # ---------------------------------------------------------- 2. muestrear
    def fila(self, t, dedo, **valores):
        f = [NAN] * len(COLUMNAS)
        f[COL['t']], f[COL['finger']] = t, float(dedo)
        for k, v in valores.items():
            f[COL[k]] = float(v)
        self.filas.append(f)

    def on_angulos(self, msg, origen, primera):
        """Angulos de Captury (columnas mcp..) o de MediaPipe (mp_mcp..)."""
        self.ultimo = time.monotonic()
        if self.midiendo:
            return
        ang = dict(zip(msg.name, msg.position))
        t = segundos(msg.header.stamp)
        c = COL[primera]
        for i, d in enumerate(DEDOS, start=1):
            v = [ang.get(f'{d}_{a}', NAN) for a in ARTICULACIONES]
            if any(math.isfinite(x) for x in v):
                self.fila(t, i, **{COLUMNAS[c + k]: v[k] for k in range(3)})
        self.cuenta[origen] += 1

    def on_esp32(self, msg):
        """[t_pub] + 4 dedos x (t_dist, dist mm, t_corr, corr mA, speed, set_point)."""
        self.ultimo = time.monotonic()
        if self.midiendo:
            return
        d, off = msg.data, msg.layout.data_offset
        t_pub = d[0] if off >= 1 and len(d) > 0 else NAN
        for i in range(len(DEDOS)):
            b = off + 6 * i
            if len(d) < b + 6:
                break
            t_dist, dist, t_corr, corr, speed, sp = d[b:b + 6]
            t = t_dist if math.isfinite(t_dist) else t_pub
            if not math.isfinite(t):
                # reloj del ESP32 aun sin sincronizar: hora de llegada
                t = self.get_clock().now().nanoseconds * 1e-9
                if not self.aviso_reloj:
                    self.aviso_reloj = True
                    self.get_logger().warn('El ESP32 no manda hora (reloj sin sincronizar): '
                                           'uso la hora de llegada para esas muestras')
            self.fila(t, i + 1, s=dist, t_current=t_corr, current=corr, speed=speed,
                      set_point=sp)
        self.cuenta['esp32'] += 1

    def vigilar(self):
        """Cada segundo: limite de espera de la medida y fin por falta de datos."""
        ahora = time.monotonic()
        if self.midiendo and ahora - self.inicio > self.espera:
            self.get_logger().warn(f'{self.espera:.0f} s sin completar la medida de las '
                                   f'falanges ({len(self.muestra)}/{self.muestras} poses).')
            self.terminar_medida()
        if (self.fin_sin_datos > 0 and self.ultimo is not None and not self.midiendo
                and ahora - self.ultimo > self.fin_sin_datos):
            print(f'{self.fin_sin_datos:.0f} s sin mensajes: fin del test.', flush=True)
            raise SystemExit

    # ----------------------------------------------------------- 3. exportar
    def exportar(self):
        """Escribe test_<numero>.csv. Se llama una vez, al terminar."""
        if self.exportado:
            return
        self.exportado = True
        if not self.filas:
            print('extractor: no hay muestras, no se exporta ningun test.', flush=True)
            return
        self.carpeta.mkdir(parents=True, exist_ok=True)
        n = self.numero
        if n < 0 or (self.carpeta / f'test_{n}.csv').exists():
            usados = [int(m.group(1)) for f in os.listdir(self.carpeta)
                      if (m := re.fullmatch(r'test_(\d+)\.csv', f))]
            libre = max(usados, default=0) + 1
            if n >= 0:
                print(f'extractor: test_{n}.csv ya existe, uso test_{libre}.csv', flush=True)
            n = libre
        ruta = self.carpeta / f'test_{n}.csv'

        largos = [self.longitud.get(f'{d}_{a}', (NAN, NAN))[0]
                  for d in DEDOS for a in ARTICULACIONES]
        self.filas.sort(key=lambda f: f[0] if math.isfinite(f[0]) else math.inf)
        dec = [DECIMALES.get(c, 3) for c in COLUMNAS]
        # Se escribe con otro nombre y se renombra al final: nunca queda un
        # test_<numero>.csv a medias
        parcial = ruta.with_suffix('.parcial')
        with open(parcial, 'w') as fh:
            fh.write(','.join(texto(v, 2) for v in largos) + '\n')
            fh.write(','.join(COLUMNAS) + '\n')
            for f in self.filas:
                fh.write(','.join(texto(v, k) for v, k in zip(f, dec)) + '\n')
        parcial.replace(ruta)
        print(f'extractor: exportado {ruta}  ({len(self.filas)} filas; mensajes: '
              f'Captury {self.cuenta["captury"]}, MediaPipe {self.cuenta["mediapipe"]}, '
              f'ESP32 {self.cuenta["esp32"]})' + (f'  bag: {self.bag}' if self.bag else ''),
              flush=True)


def main():
    rclpy.init()
    node = None
    try:
        node = Extractor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    except Exception:
        # Al cerrar, rclpy puede fallar leyendo un mensaje a medias: no es un
        # error. Cualquier otro si lo es (igual se exporta lo que haya).
        if rclpy.ok():
            raise
    finally:
        # Con ros2 launch, Ctrl+C llega dos veces (terminal y launch): el
        # segundo no debe cortar la escritura del test
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node is not None:
            node.exportar()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
