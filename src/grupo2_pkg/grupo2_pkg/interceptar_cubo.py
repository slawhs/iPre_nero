#!/usr/bin/env python3
"""P2: intercepcion del cubo en la cinta con el sensor de proximidad.

El brazo espera sobre la cinta con la pinza abierta y los dedos alineados con
la via. El sensor (al inicio de la cinta, mirando en +Y) da la posicion del cubo;
con un ajuste lineal de las ultimas lecturas se estima su velocidad y se predice
cuando llega a y_encuentro, donde lo para el dedo delantero. La bajada se ordena
t_bajada + margen segundos antes, para que el dedo ya este en la via.

recoger_cubo.py (P3) reutiliza esta clase con otro punto de encuentro.

  publica  /commands/waypoints       grupo2_interfaces/Waypoint  pose del pinch_site o apertura
  publica  /commands/cancel_waypoint std_msgs/UInt16             cancelar un comando por id
  escucha  /proximity                sensor_msgs/Range           distancia al cubo
  escucha  /ik/state                 grupo2_interfaces/IKState   error de ik_nero respecto al objetivo
  escucha  /feedback/joint_states    sensor_msgs/JointState      apertura real

waypoint_manager ejecuta los comandos en orden, uno tras otro.

Fases: ESPERA -> SOBREVOLAR (abre la pinza a la vez) -> MEDIR -> BAJAR -> VERIFICAR -> FIN
"""

import math
import os
import time
from collections import deque

import yaml

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from grupo2_interfaces.msg import IKState, Waypoint
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, Range


def suscritos(node, topic, *nombres):
    """True si los nodos `nombres` ya estan suscritos a `topic`.

    No basta con get_subscription_count() > 0: el ros2 bag record que lanzan las
    rutinas tambien cuenta como suscriptor, y los waypoints se publican una sola
    vez (VOLATILE), asi que se perderian si waypoint_manager aun no se descubrio.
    """
    presentes = {info.node_name for info in node.get_subscriptions_info_by_topic(topic)}
    return all(nombre in presentes for nombre in nombres)
from std_msgs.msg import UInt16


# Orientacion del pinch_site (roll, pitch, yaw, en grados): pinza 30 grados inclinada hacia fuera,
# apertura a lo largo de la via (+Y). Alcanzable por la IK del brazo.
RPY_PINCH_DEG = (-92.564, 60.493, -180.0)

# Pose del pinch_site (centro de los dedos) sobre el cubo en y = 0 (cubo a
# [-0.55, 0.0, 0.12] de base_link). Equivale a la antigua pose de link7
# (-0.4889, -0.0235, 0.2409) con esta misma orientacion.
OBJETIVO_PINCH = (-0.5563, 0.0, 0.1239)

ESPERA = 'espera'
SOBREVOLAR = 'sobrevolar'
MEDIR = 'medir'
BAJAR = 'bajar'
VERIFICAR = 'verificar'
FIN = 'fin'


class InterceptarCubo(Node):
    def __init__(self, nombre='interceptar_cubo', **defaults):
        super().__init__(nombre)

        self.setup_parameters(defaults)
        self.init_communications()

        self.fase = ESPERA
        self.t0 = None

        self.ik_state = None           # ultimo IKState de ik_nero
        self.apertura = None
        self.q_brazo = None            # joint1..7 medidas
        self.aviso_pose_inicial = False
        self.muestras = deque()        # (t, y_cubo) de las lecturas validas
        self.estimacion = None         # (y, v, t) del ultimo ajuste
        self.t_orden_bajada = None
        self.hist_bajada = deque()     # (t, error_pos) durante la bajada

        self.get_logger().info(
            f'Encuentro en y = {self.y_int:.3f} m. Bajada de {self.altura:.2f} m, '
            f'T_bajada = {self.t_bajada:.2f} s. Waypoints a "{self.waypoint_topic}".')

    # ========================================================
    # PARAMETROS Y COMUNICACIONES
    # ========================================================

    def setup_parameters(self, defaults):
        p = {
            'waypoint_topic': '/commands/waypoints',
            'objetivo_pinch': list(OBJETIVO_PINCH),    # m, pose de bajada
            'rpy_pinch': list(RPY_PINCH_DEG),         # grados: roll, pitch, yaw
            # Orientacion intermedia (roll, pitch, yaw en grados) para llegar al sobrevuelo, solo
            # si usar_aproximacion. Sirve cuando ir directo a rpy_pinch puede girar la muneca
            # hacia un limite articular (p. ej. pinza girada -90: joint7 cerca de -1.571).
            'usar_aproximacion': False,
            'rpy_aproximacion': [0.0, 0.0, 0.0],      # grados
            'altura_sobrevuelo': 0.08,                # m sobre el objetivo
            'sensor_y': -0.90,                        # m, posicion del sensor en Y
            'medio_cubo': 0.02,                       # m, del frente al centro del cubo
            'y_max_medida': 1.0,                      # m, lecturas mas alla se ignoran
            't_bajada': 1.0,                          # s, lo que tarda la bajada
            'margen': 0.2,                            # s, adelanto extra
            'y_encuentro': -0.09,                     # m, donde el dedo delantero para el cubo
            'ventana': 1.0,                           # s de lecturas para el ajuste
            # Modo linea: velocidad = promedio de n_velocidades tramos consecutivos de las
            # lecturas de los primeros t_velocidades s desde que el cubo arranca (cerca del
            # sensor la lectura es mejor). 0 o 1 = la velocidad del ajuste en curso.
            'n_velocidades': 0,
            't_velocidades': 2.0,                     # s
            'min_muestras': 4,
            # Modo linea: el cubo cuenta como "en marcha" solo cuando, en las ultimas
            # lecturas_movimiento lecturas, la mediana de las ultimas 5 supera a la de las primeras
            # 5 en avance_movimiento y al menos orden_movimiento de los pares de lecturas estan en
            # orden (la posterior mas lejos). Las medianas ignoran picos sueltos. Antes de eso no
            # se mide la velocidad ni se cierra; las lecturas del cubo quieto se descartan.
            # Al poner el cubo en la cinta la mano y el cubo recien apoyado dan lecturas raras:
            # con ignorar_inicio, si el sensor ve algo a menos de rango_ignorar se descartan
            # t_ignorar_inicio s de lecturas desde ahi. Lo que aparece mas lejos no se descarta.
            'ignorar_inicio': False,
            't_ignorar_inicio': 0.5,                  # s
            'rango_ignorar': 0.15,                    # m, lectura del sensor "muy cerca"
            'lecturas_movimiento': 16,                # 0.4 s a 40 Hz
            'avance_movimiento': 0.008,               # m
            'orden_movimiento': 0.75,                 # fraccion de pares en orden (0.5 = ruido)
            'v_min': 0.01,                            # m/s, por debajo el cubo esta quieto
            'atipico': 0.03,                          # m, residuo para descartar lectura
            'apertura_abierta': 0.10,                 # m
            'umbral_abierto': 0.085,                  # m
            'tol_pos': 0.015,                         # m
            'tol_rot': 0.05,                          # rad, error de orientacion para dar por llegado
            # Cerrar la pinza antes de llegar abajo: segundos de anticipacion respecto de la
            # llegada estimada (error restante / velocidad de bajada). 0 = cerrar al llegar.
            'adelanto_cierre': 0.0,                   # s
            # Esperar abajo: el brazo baja al punto de agarre ANTES de que llegue el cubo y
            # espera ahi con la pinza abierta (dedos perpendiculares a la cinta: el cubo pasa
            # entre ellos). Solo se cronometra el cierre: se ordena latencia_cierre segundos
            # antes de la llegada estimada. Sin bajada que predecir (t_bajada/margen no se usan).
            'esperar_abajo': False,
            'latencia_cierre': 0.12,                  # s, orden de cierre -> dedos tocan el cubo
            # Antiguedad de cada lectura al llegar (medida del URM37 + serie). Se resta del
            # sello de tiempo. Error proporcional a la velocidad: no lo corrige la calibracion
            # en estatico.
            'latencia_sensor': 0.0,                   # s
            # Ajuste del cierre segun la velocidad estimada (esperar_abajo, ambos modos de sensor).
            # Se suma a la llegada estimada: dt = ajuste_t + ajuste_k * v + ajuste_dist / v
            # (positivo = cerrar mas tarde). ajuste_dist es un error fijo de posicion (pesa mas
            # lento); ajuste_k un error que crece con la velocidad.
            'ajuste_velocidad': False,
            'ajuste_t': 0.0,                          # s
            'ajuste_k': 0.0,                          # s por m/s
            'ajuste_dist': 0.0,                       # m
            # Calibracion del punto de agarre (calibrar_agarre): lectura del sensor con el cubo
            # entre los dedos. Si existe y es del mismo objetivo_pinch, fija sensor_y para que
            # esa lectura sea y_encuentro.
            'usar_calibracion': False,
            'archivo_calibracion': '~/.ros/grupo2/calibracion_agarre.yaml',
            # Modo del sensor:
            #   'linea'   : al inicio de la cinta mirando en +Y, mide la distancia al cubo
            #               (sensor_y, y_max_medida, ventana...).
            #   'lateral' : al costado de la cinta, antes del punto de agarre, mirando a
            #               traves de ella. Mide cuanto tarda el cubo en pasar por el haz:
            #               v = largo_efectivo / tiempo tapado, y con el centro del paso y la
            #               distancia al agarre predice la llegada. Solo con esperar_abajo.
            'modo_sensor': 'linea',
            'sensor_lateral_y': 0.175,                # m, y del haz (10 cm antes de y_encuentro)
            'largo_efectivo': 0.05,                   # m, largo del cubo en la cinta + ancho del haz
            'umbral_deteccion': 0.03,                 # m bajo el reposo para contar "cubo" (sin lectura de cubo)
            'lecturas_flanco': 2,                     # lecturas seguidas para aceptar entrada/salida
            't_paso_max': 3.0,                        # s, mas tapado que esto = algo quieto en el haz
            'v_max': 1.0,                             # m/s
            'archivo_reposo': '~/.ros/grupo2/calibracion_sensor_lateral.yaml',
            # El primer movimiento solo sale desde la pose inicial: el camino de la IK depende
            # de donde parte el brazo (desde otra pose la muneca puede girar hacia un limite).
            'pose_inicial': [0.0, -0.40, 0.0, 2.0, 0.0, 0.0, 0.0],   # rad, joint1..7
            'tol_pose_inicial': 0.05,                 # rad, por articulacion
            'esperar_pose_inicial': True,             # False: arranca desde donde este el brazo
            'timeout': 15.0,                          # s
            'margen_pasado': 0.05,                    # m tras y_int para darlo por perdido
            't_quieto': 1.0,                          # s quieto para darlo por interceptado
            'tol_bloqueo': 0.03,                      # m alrededor de y_encuentro
        }
        p.update(defaults)
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)

        self.objetivo = np.array(self.objetivo_pinch, dtype=float)
        self.altura = float(self.altura_sobrevuelo)
        self.sobrevuelo = self.objetivo + np.array([0.0, 0.0, self.altura])
        self.y_int = float(self.y_encuentro)
        if self.modo_sensor not in ('linea', 'lateral'):
            raise ValueError(f"modo_sensor debe ser 'linea' o 'lateral', no '{self.modo_sensor}'")
        self.lateral = self.modo_sensor == 'lateral'
        if self.lateral:
            if not self.esperar_abajo:
                raise ValueError("modo_sensor 'lateral' necesita esperar_abajo: true")
            self.cargar_reposo()
        elif self.usar_calibracion:
            self.aplicar_calibracion()
        self.reiniciar_medida()

    def cargar_reposo(self):
        """Umbral del sensor lateral desde calibrar_reposo (lectura sin cubo y, si hay, con cubo)."""
        ruta = os.path.expanduser(self.archivo_reposo)
        if not os.path.exists(ruta):
            self.umbral_lateral = None
            self.get_logger().error(
                f'modo_sensor lateral sin calibracion de reposo ({ruta}): corre '
                f'calibrar_reposo_real.sh. No se detectara ningun cubo.')
            return
        with open(ruta) as f:
            cal = yaml.safe_load(f)
        reposo, cubo = cal.get('rango_reposo'), cal.get('rango_cubo')
        if reposo is not None and cubo is not None:
            self.umbral_lateral = (reposo + cubo) / 2
        elif reposo is not None:
            self.umbral_lateral = reposo - self.umbral_deteccion
        elif cubo is not None:
            self.umbral_lateral = cubo + 2 * self.umbral_deteccion
        else:
            self.umbral_lateral = math.inf      # reposo sin eco: cualquier eco es el cubo
        objetivo_cal = np.array(cal.get('objetivo_pinch', self.objetivo), dtype=float)
        if np.linalg.norm(objetivo_cal - self.objetivo) > 0.005:
            self.get_logger().warn(
                f'Reposo medido con la pinza en {objetivo_cal.tolist()}, ahora {self.objetivo.tolist()}: '
                f'si la pinza esta en el haz, el reposo cambio. Recalibra.')
        self.get_logger().info(
            f'Sensor lateral en y = {self.sensor_lateral_y:.3f} ({1000 * (self.y_int - self.sensor_lateral_y):.0f} mm '
            f'antes del agarre). Reposo {reposo} m, cubo {cubo} m (calibracion del {cal.get("fecha", "?")}): '
            f'cubo = lectura < {self.umbral_lateral:.3f} m. v = {self.largo_efectivo:.3f} m / tiempo tapado.')

    def reiniciar_medida(self):
        """Olvida las lecturas anteriores (cada cubo nuevo)."""
        self.muestras = deque()
        self.estimacion = None
        self.t_deteccion = None         # (linea) primera lectura en la zona de medida
        self.t_arranque = None          # (linea) primera estimacion con el cubo en marcha
        self.muestras_cubo = []         # (t, y) desde t_arranque, para promediar velocidades
        self.v_promedio = None
        self.lat_estado = 'inicio'      # inicio -> libre -> cubo -> libre ...
        self.lat_n = 0                  # lecturas seguidas del estado contrario
        self.lat_t_ultima = None        # ultima lectura del estado actual
        self.lat_t_flanco = None        # instante estimado del flanco en curso
        self.lat_t_entrada = None
        self.llegada_lateral = None     # (t_llegada, v) en reloj ROS
        self.lat_aviso_quieto = False

    def aplicar_calibracion(self):
        ruta = os.path.expanduser(self.archivo_calibracion)
        if not os.path.exists(ruta):
            self.get_logger().warn(
                f'Sin calibracion ({ruta}): uso sensor_y = {self.sensor_y:.3f} del yaml. '
                f'Corre calibrar_agarre_real.sh para medirla.')
            return
        with open(ruta) as f:
            cal = yaml.safe_load(f)
        objetivo_cal = np.array(cal['objetivo_pinch'], dtype=float)
        if np.linalg.norm(objetivo_cal - self.objetivo) > 0.005:
            self.get_logger().warn(
                f'Calibracion de otro punto de agarre ({objetivo_cal.tolist()}, ahora '
                f'{self.objetivo.tolist()}): NO se usa, sensor_y = {self.sensor_y:.3f}. Recalibra.')
            return
        anterior = self.sensor_y
        self.sensor_y = self.y_int - float(cal['rango_agarre']) - self.medio_cubo
        self.get_logger().info(
            f'Calibracion del {cal.get("fecha", "?")}: cubo entre los dedos a '
            f'{cal["rango_agarre"]:.3f} m del sensor -> sensor_y = {self.sensor_y:.3f} '
            f'(yaml {anterior:.3f}).')

    def init_communications(self):
        self.pub_waypoint = self.create_publisher(Waypoint, self.waypoint_topic, 10)
        self.pub_cancelar = self.create_publisher(UInt16, '/commands/cancel_waypoint', 10)
        self.ultimo_id = 0

        self.create_subscription(Range, '/proximity', self.proximity_cb, 10)
        self.create_subscription(IKState, '/ik/state', self.ik_state_cb, 10)
        self.create_subscription(JointState, '/feedback/joint_states', self.joint_states_cb, 10)

        self.timer = self.create_timer(0.05, self.rutina_cb)
        # El cierre (esperar_abajo) se decide a 200 Hz: a 20 Hz el redondeo seria de hasta
        # 50 ms, 1.5 cm a 0.3 m/s.
        self.timer_cierre = self.create_timer(0.005, self.cierre_cb)

    # ========================================================
    # CALLBACKS
    # ========================================================

    def ik_state_cb(self, msg):
        self.ik_state = msg
        if self.fase == BAJAR and self.adelanto_cierre > 0.0:
            self.vigilar_cierre_anticipado(msg)

    def vigilar_cierre_anticipado(self, msg):
        """Durante la bajada (a 200 Hz, con /ik/state): si la llegada estimada esta a menos de
        adelanto_cierre segundos, pasa a la siguiente fase sin esperar a estar abajo."""
        t = msg.target.position
        if math.dist((t.x, t.y, t.z), self.objetivo) > 1e-6 or not math.isfinite(msg.error_pos):
            return
        ahora = time.monotonic()
        self.hist_bajada.append((ahora, msg.error_pos))
        while self.hist_bajada and ahora - self.hist_bajada[0][0] > 0.10:
            self.hist_bajada.popleft()
        if len(self.hist_bajada) < 5 or ahora - self.hist_bajada[0][0] < 0.05:
            return
        (t0, e0), (t1, e1) = self.hist_bajada[0], self.hist_bajada[-1]
        v = (e0 - e1) / (t1 - t0)          # m/s con que se acorta el error
        if v <= 1e-3:
            return
        restante = e1 / v
        if restante <= self.adelanto_cierre:
            bajada = ahora - self.t_orden_bajada
            self.get_logger().info(
                f'Cierre anticipado: faltan {1000 * e1:.0f} mm (~{restante:.2f} s) para llegar abajo, '
                f'{bajada:.2f} s desde la orden de bajada.')
            self.al_bajar()

    def joint_states_cb(self, msg):
        if 'gripper' in msg.name:
            i = msg.name.index('gripper')
            if i < len(msg.position):
                self.apertura = float(msg.position[i])
        nombres = [f'joint{k}' for k in range(1, 8)]
        if all(n in msg.name and msg.name.index(n) < len(msg.position) for n in nombres):
            self.q_brazo = [float(msg.position[msg.name.index(n)]) for n in nombres]

    def en_pose_inicial(self):
        return self.q_brazo is not None and max(
            abs(q - q0) for q, q0 in zip(self.q_brazo, self.pose_inicial)) < self.tol_pose_inicial

    def proximity_cb(self, msg):
        if self.lateral:
            if self.fase == MEDIR:
                self.lateral_cb(msg)
            return
        if not (msg.min_range < msg.range < msg.max_range):
            return  # sin eco
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 - self.latencia_sensor
        y = self.sensor_y + msg.range + self.medio_cubo
        if y > self.y_max_medida:
            return  # el dedo tapa el cubo: se sigue con la ultima estimacion
        if self.ignorar_inicio and self.fase == MEDIR and self.t_arranque is None:
            if self.t_deteccion is None and msg.range < self.rango_ignorar:
                self.t_deteccion = t
                self.get_logger().info(
                    f'Algo muy cerca del sensor ({100 * msg.range:.1f} cm): ignoro '
                    f'{self.t_ignorar_inicio:.2f} s de lecturas.')
            if self.t_deteccion is not None and t - self.t_deteccion < self.t_ignorar_inicio:
                return
        self.muestras.append((t, y))
        while self.muestras and t - self.muestras[0][0] > self.ventana:
            self.muestras.popleft()
        if self.fase == MEDIR and self.t_arranque is None:
            if not self.en_marcha():
                self.estimacion = None   # quieto: ni velocidad ni cierre
                return
            # Arranque confirmado: se olvidan las lecturas del cubo quieto.
            n = self.lecturas_movimiento
            self.t_arranque = self.muestras[-n][0]
            while self.muestras[0][0] < self.t_arranque:
                self.muestras.popleft()
            self.muestras_cubo = list(self.muestras)
            self.get_logger().info(
                f'Cubo en marcha ({n} lecturas en {t - self.t_arranque:.2f} s). Midiendo velocidad.')
            self.estimacion = self.ajustar()
            return
        self.estimacion = self.ajustar()
        if (self.fase == MEDIR and self.v_promedio is None and self.estimacion is not None
                and self.estimacion[1] < self.v_min and t - self.t_arranque > 0.3):
            # Falso arranque (ruido): el ajuste dice que esta quieto. Se vuelve a esperar.
            self.get_logger().warn('Falso arranque: el cubo sigue quieto. Esperando que se mueva.')
            self.t_arranque = None
            self.muestras_cubo = []
            self.estimacion = None
            return
        if self.n_velocidades > 1 and self.fase == MEDIR and self.v_promedio is None and self.t_arranque is not None:
            self.muestras_cubo.append((t, y))
            if t - self.t_arranque >= self.t_velocidades:
                self.promediar_velocidades()

    def en_marcha(self):
        """Las ultimas lecturas_movimiento lecturas avanzan siempre y suman avance_movimiento."""
        n = self.lecturas_movimiento
        if len(self.muestras) < n:
            return False
        ys = np.array([m[1] for m in list(self.muestras)[-n:]])
        k = min(5, n // 3)
        avance = np.median(ys[-k:]) - np.median(ys[:k])
        i, j = np.triu_indices(n, 1)
        return bool(avance >= self.avance_movimiento
                    and np.mean(ys[j] > ys[i]) >= self.orden_movimiento)

    def promediar_velocidades(self):
        """Velocidad = promedio de n_velocidades tramos de las lecturas desde el arranque."""
        if self.v_promedio is not None or len(self.muestras_cubo) < 2:
            return
        t, y = np.array(self.muestras_cubo).T
        fin = min(t[-1], self.t_arranque + self.t_velocidades)
        bordes = np.linspace(self.t_arranque, fin, self.n_velocidades + 1)
        vs = []
        for a, b in zip(bordes[:-1], bordes[1:]):
            m = (t >= a) & (t <= b)
            if m.sum() < self.min_muestras:
                continue
            tt, yy = t[m] - t[m][-1], y[m]
            p = np.polyfit(tt, yy, 1)
            # Sin picos: se descartan las lecturas a mas de 'atipico' de la recta y se reajusta.
            bien = np.abs(yy - np.polyval(p, tt)) < self.atipico
            if bien.sum() >= self.min_muestras and not bien.all():
                p = np.polyfit(tt[bien], yy[bien], 1)
            vs.append(float(p[0]))
        if not vs:
            return
        self.v_promedio = float(np.mean(vs))
        self.get_logger().info(
            f'Velocidad del cubo: {len(vs)} tramos en {fin - self.t_arranque:.2f} s -> '
            + ', '.join(f'{v:.3f}' for v in vs) + f' m/s, promedio {self.v_promedio:.3f} m/s.')

    def v_usada(self):
        """Velocidad para predecir la llegada: el promedio si ya esta, si no la del ajuste."""
        return self.v_promedio if self.v_promedio is not None else self.estimacion[1]

    def lateral_cb(self, msg):
        """Sensor lateral: flancos de entrada y salida del cubo en el haz."""
        if self.umbral_lateral is None or self.llegada_lateral is not None:
            return
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 - self.latencia_sensor
        eco = msg.min_range < msg.range < msg.max_range
        tapado = eco and msg.range < self.umbral_lateral
        if self.lat_estado == 'inicio':
            # Primero lecturas de reposo: un cubo ya metido en el haz no se puede cronometrar.
            self.lat_n = self.lat_n + 1 if not tapado else 0
            self.lat_t_ultima = t
            if self.lat_n >= self.lecturas_flanco:
                self.lat_estado, self.lat_n = 'libre', 0
            return
        cambio = tapado if self.lat_estado == 'libre' else not tapado
        if not cambio:
            self.lat_n = 0
            self.lat_t_ultima = t
            if (self.lat_estado == 'cubo' and not self.lat_aviso_quieto
                    and t - self.lat_t_entrada > self.t_paso_max):
                self.lat_aviso_quieto = True
                self.get_logger().warn(
                    f'Algo lleva mas de {self.t_paso_max:.1f} s quieto en el haz ({msg.range:.3f} m): '
                    f'se ignora hasta que salga.')
            return
        if self.lat_n == 0:
            # Flanco entre la ultima lectura del estado anterior y la primera del nuevo.
            self.lat_t_flanco = t if self.lat_t_ultima is None else (self.lat_t_ultima + t) / 2
        self.lat_n += 1
        if self.lat_n < self.lecturas_flanco:
            return
        self.lat_n = 0
        self.lat_t_ultima = t
        if self.lat_estado == 'libre':
            self.lat_estado = 'cubo'
            self.lat_t_entrada = self.lat_t_flanco
            self.lat_aviso_quieto = False
            self.get_logger().info(f'Sensor lateral: cubo entra en el haz ({msg.range:.3f} m).')
            return
        self.lat_estado = 'libre'
        paso = self.lat_t_flanco - self.lat_t_entrada
        v = self.largo_efectivo / paso if paso > 0 else math.inf
        if paso > self.t_paso_max or not self.v_min <= v <= self.v_max:
            self.get_logger().warn(
                f'Sensor lateral: paso de {paso:.3f} s (v = {v:.3f} m/s) fuera de rango: se ignora.')
            return
        centro = (self.lat_t_entrada + self.lat_t_flanco) / 2
        llegada = centro + (self.y_int - self.sensor_lateral_y) / v
        self.llegada_lateral = (llegada, v)
        ahora = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(
            f'Sensor lateral: cubo tapo el haz {1000 * paso:.0f} ms -> v = {v:.3f} m/s, llega al agarre '
            f'en {llegada - ahora:.3f} s.')

    # ========================================================
    # ESTIMACION DEL CUBO
    # ========================================================

    def ajustar(self):
        """Ajuste lineal y(t) sobre la ventana: devuelve (y, v, t) en la ultima muestra."""
        if len(self.muestras) < self.min_muestras:
            return None
        t, y = np.array(self.muestras).T
        v, y0 = np.polyfit(t - t[-1], y, 1)
        buenas = np.abs(y - (y0 + v * (t - t[-1]))) < self.atipico
        if buenas.sum() < self.min_muestras:
            return None
        if not buenas.all():
            v, y0 = np.polyfit(t[buenas] - t[-1], y[buenas], 1)
        return float(y0), float(v), float(t[-1])

    def tiempo_hasta_intercepcion(self):
        """Segundos hasta que el cubo llega a y_int, contados desde ahora."""
        y, _, t = self.estimacion
        v = self.v_usada()
        edad = self.get_clock().now().nanoseconds * 1e-9 - t
        return (self.y_int - y) / v - edad

    def y_actual(self):
        y, _, t = self.estimacion
        return y + self.v_usada() * (self.get_clock().now().nanoseconds * 1e-9 - t)

    # ========================================================
    # ORDENES
    # ========================================================

    def nuevo_waypoint(self, comando):
        """Waypoint con un id nuevo (1..65535) para poder cancelarlo."""
        self.ultimo_id = self.ultimo_id % 65535 + 1
        msg = Waypoint()
        msg.id = self.ultimo_id
        msg.command = comando
        return msg

    def enviar_pose(self, pos, rpy=None):
        """Encola un movimiento del pinch_site a pos (rpy_pinch salvo otro, en grados); devuelve su id."""
        msg = self.nuevo_waypoint(Waypoint.COMMAND_MOVE)
        msg.position.x, msg.position.y, msg.position.z = map(float, pos)
        msg.roll, msg.pitch, msg.yaw = map(float, self.rpy_pinch if rpy is None else rpy)
        self.pub_waypoint.publish(msg)
        return msg.id

    def enviar_gripper(self, apertura):
        """Encola una apertura del gripper; devuelve su id."""
        msg = self.nuevo_waypoint(Waypoint.COMMAND_GRIPPER)
        msg.gripper_width = float(apertura)
        self.pub_waypoint.publish(msg)
        return msg.id

    def cancelar(self, waypoint_id):
        """Deja de esperar un comando: el siguiente de la cola se ejecuta ya."""
        self.pub_cancelar.publish(UInt16(data=waypoint_id))

    # ========================================================
    # RUTINA
    # ========================================================

    def cambiar_fase(self, fase):
        self.fase = fase
        self.t0 = time.monotonic()

    def expirado(self):
        return time.monotonic() - self.t0 > self.timeout

    def cerca_de(self, objetivo, rpy=None, tol=None, tol_rot=None):
        """True si ik_nero va hacia `objetivo` con orientacion `rpy` en grados (rpy_pinch por
        defecto) y ya esta a menos de tol_pos y tol_rot de esa pose."""
        if self.ik_state is None:
            return False

        t = self.ik_state.target
        objetivo_ik = (t.position.x, t.position.y, t.position.z)
        q_ik = np.array([t.orientation.x, t.orientation.y, t.orientation.z, t.orientation.w])
        rpy = self.rpy_pinch if rpy is None else rpy
        q = Rotation.from_euler('xyz', rpy, degrees=True).as_quat()

        if math.dist(objetivo_ik, objetivo) > 1e-6:
            return False  # el estado corresponde a otra pose
        if abs(float(np.dot(q_ik, q))) < 0.9999 * np.linalg.norm(q_ik) * np.linalg.norm(q):
            return False  # misma posicion, otra orientacion (p. ej. el paso intermedio)

        tol = self.tol_pos if tol is None else tol
        tol_rot = self.tol_rot if tol_rot is None else tol_rot
        return self.ik_state.error_pos < tol and self.ik_state.error_rot < tol_rot

    def al_bajar(self):
        """Siguiente fase con la pinza abajo."""
        self.cambiar_fase(VERIFICAR)

    def ir_a_posicion(self):
        """Abre la pinza y va a esperar el cubo (sobrevuelo, y abajo si esperar_abajo)."""
        self.enviar_gripper(self.apertura_abierta)
        if self.usar_aproximacion:
            # Primero al sobrevuelo con la orientacion intermedia, luego girar ahi mismo
            self.enviar_pose(self.sobrevuelo, self.rpy_aproximacion)
            self.get_logger().info(
                f'Aproximacion con orientacion intermedia '
                f'{list(self.rpy_aproximacion)} grados.')
        self.enviar_pose(self.sobrevuelo)
        self.get_logger().info(
            f'Abriendo pinza a {100 * self.apertura_abierta:.0f} cm y sobrevolando '
            f'{np.round(self.sobrevuelo, 3)}.')
        if self.esperar_abajo:
            self.enviar_pose(self.objetivo)
            self.get_logger().info(
                f'Luego baja al punto de agarre {np.round(self.objetivo, 3)} y espera '
                f'ahi el cubo con la pinza abierta.')
        self.cambiar_fase(SOBREVOLAR)

    def terminar(self, mensaje, aviso=False):
        (self.get_logger().warn if aviso else self.get_logger().info)(mensaje)
        self.fase = FIN

    def ajuste_cierre(self, v):
        """s que se suman a la llegada estimada (ajuste_velocidad)."""
        if not self.ajuste_velocidad or v <= 0:
            return 0.0
        return self.ajuste_t + self.ajuste_k * v + self.ajuste_dist / v

    def cierre_cb(self):
        """esperar_abajo: ordena el cierre latencia_cierre s antes de la llegada estimada."""
        if not self.esperar_abajo or self.fase != MEDIR:
            return
        if self.lateral:
            if self.llegada_lateral is None:
                return
            llegada, v = self.llegada_lateral
            ajuste = self.ajuste_cierre(v)
            restante = llegada + ajuste - self.get_clock().now().nanoseconds * 1e-9
            if restante <= self.latencia_cierre:
                self.t_orden_bajada = time.monotonic()
                (self.get_logger().warn if restante < 0 else self.get_logger().info)(
                    f'Cerrando: cubo a {v:.3f} m/s, llega en {restante:.3f} s (latencia_cierre '
                    f'{self.latencia_cierre:.3f} s, ajuste {1000 * ajuste:+.0f} ms)' + ('. TARDE: acerca menos el sensor o sube su distancia.'
                                                        if restante < 0 else '.'))
                self.cambiar_fase(BAJAR)
                self.al_bajar()
            return
        if self.estimacion is None:
            return
        if self.estimacion[1] < self.v_min:
            return
        if self.n_velocidades > 1 and self.v_promedio is None and self.t_arranque is not None:
            # El cubo salio de la zona de medida antes de t_velocidades: promediar lo que hay.
            ahora = self.get_clock().now().nanoseconds * 1e-9
            if ahora - self.estimacion[2] > 0.1:
                self.promediar_velocidades()
        v = self.v_usada()
        ajuste = self.ajuste_cierre(v)
        restante = self.tiempo_hasta_intercepcion() + ajuste
        if restante <= self.latencia_cierre:
            self.t_orden_bajada = time.monotonic()
            fuente = ('promedio' if self.v_promedio is not None
                      else 'ajuste en curso, sin promedio aun' if self.n_velocidades > 1 else 'ajuste')
            self.get_logger().info(
                f'Cerrando: cubo en y = {self.y_actual():.3f} m a {v:.3f} m/s ({fuente}), '
                f'llega en {restante:.3f} s (latencia_cierre {self.latencia_cierre:.3f} s, '
                f'ajuste {1000 * ajuste:+.0f} ms).')
            self.cambiar_fase(BAJAR)   # la pinza ya esta abajo
            self.al_bajar()

    def rutina_cb(self):
        if self.fase == ESPERA:
            listo = (self.ik_state is not None
                     and suscritos(self, self.waypoint_topic, 'waypoint_manager')
                     and suscritos(self, '/commands/cancel_waypoint', 'waypoint_manager'))
            if listo and self.esperar_pose_inicial and not self.en_pose_inicial():
                if not self.aviso_pose_inicial:
                    self.get_logger().warn(
                        'Esperando que el brazo este en la pose inicial '
                        f'{self.pose_inicial} antes del primer movimiento (no se mueve nada).')
                    self.aviso_pose_inicial = True
                listo = False
            if not listo:
                self.listo_desde = None
                return
            # 1 s de margen para que waypoint_manager tambien empareje este publicador
            if getattr(self, 'listo_desde', None) is None:
                self.listo_desde = time.monotonic()
            if time.monotonic() - self.listo_desde >= 1.0:
                self.ir_a_posicion()

        elif self.fase == SOBREVOLAR:
            abierta = self.apertura is not None and self.apertura >= self.umbral_abierto
            espera = self.objetivo if self.esperar_abajo else self.sobrevuelo
            if abierta and self.cerca_de(espera):
                self.get_logger().info('En posicion. Midiendo el cubo con el sensor...')
                self.reiniciar_medida()
                self.cambiar_fase(MEDIR)
            elif self.expirado():
                self.terminar(
                    'No se alcanzo el sobrevuelo con la pinza abierta (IK rechazada?).', aviso=True)

        elif self.fase == MEDIR:
            if self.estimacion is None:
                return
            y, v, _ = self.estimacion
            if v < self.v_min:
                return  # cubo quieto o sin medir aun
            # El mismo restante que ve cierre_cb (con el ajuste): si aqui se usara el tiempo
            # a secas, un ajuste positivo mayor que latencia_cierre adelantaria este aborto al
            # punto de cierre y la pinza no cerraria nunca.
            restante = self.tiempo_hasta_intercepcion() + self.ajuste_cierre(self.v_usada())
            if restante < 0.0:
                self.terminar(
                    f'Tarde: el cubo ya paso y_encuentro (y = {self.y_actual():.3f} m) antes de '
                    f'tener el brazo listo.', aviso=True)
                return
            if self.esperar_abajo:
                return  # el cierre lo decide cierre_cb
            if restante <= self.t_bajada + self.margen:
                self.enviar_pose(self.objetivo)
                self.t_orden_bajada = time.monotonic()
                self.hist_bajada.clear()
                self.get_logger().info(
                    f'Bajando: cubo en y = {self.y_actual():.3f} m a {v:.3f} m/s, '
                    f'llega en {restante:.2f} s.')
                self.cambiar_fase(BAJAR)

        elif self.fase == BAJAR:
            if self.cerca_de(self.objetivo):
                bajada = time.monotonic() - self.t_orden_bajada
                self.get_logger().info(
                    f'Pinza abajo. Bajada real: {bajada:.2f} s (t_bajada = {self.t_bajada:.2f} s).')
                self.al_bajar()
            elif self.expirado():
                self.terminar('No se alcanzo el punto de bajada.', aviso=True)

        elif self.fase == VERIFICAR:
            if time.monotonic() - self.t_orden_bajada > self.timeout:
                self.terminar('Sin conclusion: el cubo no se detuvo ni paso de largo.', aviso=True)
                return
            if self.estimacion is None:
                return
            y, v, _ = self.estimacion
            if y > self.y_int + self.margen_pasado:
                self.terminar(
                    f'NO INTERCEPTADO: el cubo siguio de largo (y = {y:.3f} m). '
                    f'Sube t_bajada.', aviso=True)
            elif abs(v) < self.v_min and abs(y - self.y_int) < self.tol_bloqueo:
                if time.monotonic() - self.t0 >= self.t_quieto:
                    self.terminar(f'INTERCEPTADO: cubo detenido en y = {y:.3f} m.')
            else:
                self.t0 = time.monotonic()  # sigue moviendose: reinicia el plazo quieto


def main(args=None):
    rclpy.init(args=args)
    node = InterceptarCubo()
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
