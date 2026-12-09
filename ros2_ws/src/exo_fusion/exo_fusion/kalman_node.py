"""Filtro de Kalman: fusiona MediaPipe y el ESP32 en los angulos de los dedos.

Un filtro por dedo del exoesqueleto (index, middle, ring, pinky).

Estado de cada dedo:  x = [mcp, pip, dip, v_mcp, v_pip, v_dip]
  angulos en grados (0 = recto, flexion positiva), velocidades en grados/s.
Prediccion: velocidad constante; los cambios de velocidad son el ruido del
proceso (sigma_acel, grados/s^2).

Mediciones (las dos miden los 3 angulos directamente):
  - MediaPipe  /mano_mp/angulos : mcp, pip, dip de cada dedo.  Ruido: ruido_mp.
  - ESP32      /esp32/sensores  : el deslizamiento s (mm) se pasa a angulos con
    el modelo de MATLAB (matlab/finger_model.m, nivel 2):
        mcp = (180/pi) * (s - s0) / r_eff
        pip = k1 * mcp
        dip = k2 * pip
    Ruido: ruido_esp32 (los errores RMS L2_mcp, L2_pip, L2_dip de MATLAB).
    Mientras r_eff = 0 (modelo sin estimar) ese dedo usa solo MediaPipe;
    con k1 = 0 (o k2 = 0) el ESP32 solo corrige mcp (o mcp y pip).

Tiempo: cada medicion lleva su hora de captura (el mismo reloj del PC para
las dos fuentes). Se guardan y se procesan en orden de tiempo con un retraso
fijo (retraso, s): asi una medicion que llega un poco tarde (el ESP32 publica
cada 100 ms) entra en su lugar. Se usan las horas de los datos, no el reloj
del PC, asi funciona igual en vivo y con `ros2 bag play`.

Publica:
  /mano_kf/angulos  JointState  position = angulos (grados), velocity = grados/s
  /mano_kf/sigma    JointState  position = desviacion estandar de cada angulo (grados)
Nombres: index_mcp, index_pip, index_dip, middle_mcp, ... (igual que Captury y
MediaPipe, para compararlos directamente).

Uso:
  ros2 launch exo_fusion kalman.launch.py                 # con config/kalman.yaml
  ros2 run exo_fusion kalman_node                         # valores por defecto
"""
import heapq
import itertools
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

DEDOS = ['index', 'middle', 'ring', 'pinky']      # mismo orden que en /esp32/sensores
ARTICULACIONES = ['mcp', 'pip', 'dip']
NOMBRES = [f'{d}_{a}' for d in DEDOS for a in ARTICULACIONES]
MODELO = ['r_eff', 's0', 'k1', 'k2']                # parametros de cada dedo
CAMPOS_ESP32 = 6        # por dedo: t_dist, dist mm, t_corr, corr mA, speed, set_point
VAR_SIN_DATO = 90.0 ** 2    # varianza inicial de un angulo que aun no se midio (grados^2)
VAR_VEL_INICIAL = 200.0 ** 2  # varianza inicial de las velocidades ((grados/s)^2)
NAN = float('nan')


def segundos(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class FiltroDedo:
    """Kalman de un dedo. x = [mcp, pip, dip, v_mcp, v_pip, v_dip]."""

    def __init__(self, sigma_acel, max_hueco):
        self.sigma_acel = sigma_acel
        self.max_hueco = max_hueco
        self.x = None       # estado
        self.P = None       # covarianza
        self.t = None       # hora (s) del estado

    def _paso(self, dt):
        """F y Q de la prediccion para un paso dt (velocidad constante,
        aceleracion aleatoria constante durante el paso)."""
        F = np.eye(6)
        F[0:3, 3:6] = dt * np.eye(3)
        q = self.sigma_acel ** 2
        Q = np.zeros((6, 6))
        Q[0:3, 0:3] = q * dt ** 4 / 4 * np.eye(3)
        Q[0:3, 3:6] = Q[3:6, 0:3] = q * dt ** 3 / 2 * np.eye(3)
        Q[3:6, 3:6] = q * dt ** 2 * np.eye(3)
        return F, Q

    def activo(self, t):
        """Hay estado y no lleva mas de max_hueco s sin mediciones."""
        return self.x is not None and t - self.t <= self.max_hueco

    def en(self, t):
        """Estado y covarianza predichos para el instante t (no cambia el filtro)."""
        F, Q = self._paso(max(t - self.t, 0.0))
        return F @ self.x, F @ self.P @ F.T + Q

    def medir(self, t, z, sigma):
        """Corrige con una medicion de los 3 angulos (NaN = no se midio).
        Devuelve 'ok', o 'tarde' si es mas vieja que el estado."""
        m = np.isfinite(z)
        if self.x is not None and t < self.t:
            return 'tarde'
        if not self.activo(t):
            # primera medicion, o el dedo estuvo sin datos: empezar de nuevo
            self.x = np.r_[np.where(m, z, 0.0), np.zeros(3)]
            var = np.where(m, sigma ** 2, VAR_SIN_DATO)
            self.P = np.diag(np.r_[var, np.full(3, VAR_VEL_INICIAL)])
            self.t = t
            return 'ok'
        x, P = self.en(t)
        H = np.eye(6)[:3][m]                 # solo las articulaciones medidas
        R = np.diag(sigma[m] ** 2)
        S = H @ P @ H.T + R
        K = P @ H.T @ np.linalg.inv(S)
        self.x = x + K @ (z[m] - H @ x)
        A = np.eye(6) - K @ H
        self.P = A @ P @ A.T + K @ R @ K.T   # forma de Joseph: P queda simetrica
        self.t = t
        return 'ok'


class Kalman(Node):
    def __init__(self):
        super().__init__('kalman')
        p = self.declare_parameter
        p('ruido_mp', [10.0, 10.0, 10.0])     # grados [mcp, pip, dip]
        p('ruido_esp32', [5.0, 15.0, 15.0])   # grados [mcp, pip, dip]
        p('sigma_acel', 1000.0)               # grados/s^2
        p('latencia_mp', 0.0)                 # s que se restan a la hora de MediaPipe
        p('retraso', 0.15)                    # s de espera para ordenar las mediciones
        p('max_hueco', 0.5)                   # s sin datos de un dedo -> se reinicia
        p('frecuencia', 30.0)                 # Hz de procesamiento y publicacion
        for d in DEDOS:
            for k in MODELO:
                p(f'{d}.{k}', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.ruido = {'mediapipe': self.ruido3(g('ruido_mp'), 'ruido_mp'),
                      'esp32': self.ruido3(g('ruido_esp32'), 'ruido_esp32')}
        self.latencia_mp = float(g('latencia_mp'))
        self.retraso = max(float(g('retraso')), 0.0)
        self.modelo = {d: {k: float(g(f'{d}.{k}')) for k in MODELO} for d in DEDOS}
        self.filtros = [FiltroDedo(float(g('sigma_acel')), float(g('max_hueco')))
                        for _ in DEDOS]

        self.cola = []                      # (t, n, dedo, z, fuente), ordenada por t
        self.n = itertools.count()          # desempate en la cola
        self.t_max = -math.inf              # hora de la medicion mas nueva recibida
        self.t_pub = -math.inf              # hora del ultimo estado publicado
        self.t_esp32 = [-math.inf] * len(DEDOS)   # ultima distancia usada por dedo
        self.cuenta = {'mediapipe': 0, 'esp32': 0, 'tarde': 0}
        self.avisados = set()

        self.create_subscription(JointState, 'mano_mp/angulos', self.on_mp, 10)
        self.create_subscription(Float64MultiArray, 'esp32/sensores', self.on_esp32,
                                 qos_profile_sensor_data)   # micro-ROS: best effort
        self.pub_ang = self.create_publisher(JointState, 'mano_kf/angulos', 10)
        self.pub_sig = self.create_publisher(JointState, 'mano_kf/sigma', 10)
        self.create_timer(1.0 / max(float(g('frecuencia')), 1.0), self.procesar)
        self.create_timer(10.0, self.resumen)

        con = [d for d in DEDOS if self.modelo[d]['r_eff'] != 0.0]
        sin = [d for d in DEDOS if d not in con]
        log = self.get_logger()
        log.info(f'Kalman: MediaPipe ruido {self.ruido["mediapipe"].tolist()} grados, '
                 f'ESP32 ruido {self.ruido["esp32"].tolist()} grados, retraso {self.retraso} s')
        partes = [f'{d} (r_eff {self.modelo[d]["r_eff"]:g} mm/rad, s0 {self.modelo[d]["s0"]:g} mm,'
                  f' k1 {self.modelo[d]["k1"]:g}, k2 {self.modelo[d]["k2"]:g})' for d in con]
        log.info('ESP32 con modelo: ' + (', '.join(partes) or 'ninguno'))
        if sin:
            log.warn(f'Sin modelo del ESP32 (r_eff = 0): {", ".join(sin)} -> solo MediaPipe. '
                     'Pon r_eff, s0, k1, k2 de finger_model.m en config/kalman.yaml')

    def ruido3(self, v, nombre):
        v = np.array(v, dtype=float)
        if v.shape != (3,) or not np.all(v > 0):
            raise ValueError(f'{nombre} debe tener 3 valores positivos [mcp, pip, dip]')
        return v

    def avisar(self, clave, texto):
        if clave not in self.avisados:
            self.avisados.add(clave)
            self.get_logger().warn(texto)

    # ------------------------------------------------------------ mediciones
    def encolar(self, t, i, z, fuente):
        if not np.isfinite(z).any():
            return
        heapq.heappush(self.cola, (t, next(self.n), i, z, fuente))
        self.t_max = max(self.t_max, t)

    def on_mp(self, msg):
        t = segundos(msg.header.stamp) - self.latencia_mp
        pos = dict(zip(msg.name, msg.position))
        for i, d in enumerate(DEDOS):
            z = np.array([pos.get(f'{d}_{a}', NAN) for a in ARTICULACIONES], dtype=float)
            self.encolar(t, i, z, 'mediapipe')

    def on_esp32(self, msg):
        """[t_pub] + 4 dedos x (t_dist, dist mm, t_corr, corr mA, speed, set_point)."""
        d, off = msg.data, msg.layout.data_offset
        t_pub = d[0] if off >= 1 and len(d) > 0 else NAN
        for i, dedo in enumerate(DEDOS):
            b = off + CAMPOS_ESP32 * i
            if len(d) < b + CAMPOS_ESP32:
                break
            if self.modelo[dedo]['r_eff'] == 0.0:
                continue
            t_dist, s = d[b], d[b + 1]
            t = t_dist if math.isfinite(t_dist) else t_pub
            if not math.isfinite(t):
                self.avisar('sin_hora', 'El ESP32 no manda hora (reloj sin sincronizar): '
                            'sus datos se ignoran hasta que la mande')
                continue
            if t <= self.t_esp32[i]:
                continue    # la misma lectura repetida en otro mensaje: no contarla dos veces
            self.t_esp32[i] = t
            self.encolar(t, i, self.esp32_a_angulos(dedo, s), 'esp32')

    def esp32_a_angulos(self, dedo, s):
        """Modelo de finger_model.m: deslizamiento s (mm) -> [mcp, pip, dip] (grados)."""
        m = self.modelo[dedo]
        z = np.full(3, NAN)
        if not math.isfinite(s):
            return z
        z[0] = math.degrees((s - m['s0']) / m['r_eff'])
        if m['k1'] != 0.0:
            z[1] = m['k1'] * z[0]
            if m['k2'] != 0.0:
                z[2] = m['k2'] * z[1]
        return z

    # --------------------------------------------------------------- filtro
    def procesar(self):
        """Timer: procesa en orden las mediciones con mas de `retraso` s y publica."""
        limite = self.t_max - self.retraso
        t_ultima = None
        while self.cola and self.cola[0][0] <= limite:
            t, _, i, z, fuente = heapq.heappop(self.cola)
            if self.filtros[i].medir(t, z, self.ruido[fuente]) == 'ok':
                self.cuenta[fuente] += 1
                t_ultima = t
            else:
                self.cuenta['tarde'] += 1
        if t_ultima is not None and t_ultima > self.t_pub:
            self.publicar(t_ultima)

    def publicar(self, t):
        ang, vel, sig = [], [], []
        for f in self.filtros:
            if f.activo(t):
                x, P = f.en(t)
                ang += x[:3].tolist()
                vel += x[3:].tolist()
                sig += np.sqrt(np.diag(P)[:3]).tolist()
            else:
                ang += [NAN] * 3
                vel += [NAN] * 3
                sig += [NAN] * 3
        stamp = Time(nanoseconds=int(round(t * 1e9))).to_msg()
        for pub, pos, v in ((self.pub_ang, ang, vel), (self.pub_sig, sig, [])):
            msg = JointState(name=NOMBRES, position=pos, velocity=v)
            msg.header.stamp = stamp
            pub.publish(msg)
        self.t_pub = t

    def resumen(self):
        c = self.cuenta
        texto = (f'Kalman (10 s): {c["mediapipe"]} mediciones MediaPipe, {c["esp32"]} ESP32')
        if c['tarde']:
            texto += f', {c["tarde"]} llegaron tarde y se descartaron (sube `retraso`)'
        self.get_logger().info(texto)
        self.cuenta = dict.fromkeys(c, 0)


def main():
    rclpy.init()
    node = Kalman()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
