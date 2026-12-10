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


# Orientacion del pinch_site (x, y, z, w): pinza 30 grados inclinada hacia fuera,
# apertura a lo largo de la via (+Y). Alcanzable por la IK del brazo.
Q_PINCH = (0.348125, 0.624359, -0.597027, 0.364065)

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
            'orientacion_pinch': list(Q_PINCH),       # x, y, z, w
            # Orientacion intermedia para llegar al sobrevuelo (x, y, z, w). Ceros = sin paso
            # intermedio. Sirve cuando ir directo a orientacion_pinch puede girar la muneca
            # hacia un limite articular (p. ej. pinza girada -90: joint7 cerca de -1.571).
            'orientacion_aproximacion': [0.0, 0.0, 0.0, 0.0],
            'altura_sobrevuelo': 0.08,                # m sobre el objetivo
            'sensor_y': -0.90,                        # m, posicion del sensor en Y
            'medio_cubo': 0.02,                       # m, del frente al centro del cubo
            'y_max_medida': 1.0,                      # m, lecturas mas alla se ignoran
            't_bajada': 1.0,                          # s, lo que tarda la bajada
            'margen': 0.2,                            # s, adelanto extra
            'y_encuentro': -0.09,                     # m, donde el dedo delantero para el cubo
            'ventana': 1.0,                           # s de lecturas para el ajuste
            'min_muestras': 4,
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
            # Calibracion del punto de agarre (calibrar_agarre): lectura del sensor con el cubo
            # entre los dedos. Si existe y es del mismo objetivo_pinch, fija sensor_y para que
            # esa lectura sea y_encuentro.
            'usar_calibracion': False,
            'archivo_calibracion': '~/.ros/grupo2/calibracion_agarre.yaml',
            # El primer movimiento solo sale desde la pose inicial: el camino de la IK depende
            # de donde parte el brazo (desde otra pose la muneca puede girar hacia un limite).
            'pose_inicial': [0.0, -0.40, 0.0, 2.0, 0.0, 0.0, 0.0],   # rad, joint1..7
            'tol_pose_inicial': 0.05,                 # rad, por articulacion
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
        if self.usar_calibracion:
            self.aplicar_calibracion()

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
        if not (msg.min_range < msg.range < msg.max_range):
            return  # sin eco
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 - self.latencia_sensor
        y = self.sensor_y + msg.range + self.medio_cubo
        if y > self.y_max_medida:
            return  # el dedo tapa el cubo: se sigue con la ultima estimacion
        self.muestras.append((t, y))
        while self.muestras and t - self.muestras[0][0] > self.ventana:
            self.muestras.popleft()
        self.estimacion = self.ajustar()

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
        y, v, t = self.estimacion
        edad = self.get_clock().now().nanoseconds * 1e-9 - t
        return (self.y_int - y) / v - edad

    def y_actual(self):
        y, v, t = self.estimacion
        return y + v * (self.get_clock().now().nanoseconds * 1e-9 - t)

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

    def enviar_pose(self, pos, ori=None):
        """Encola un movimiento del pinch_site a pos (orientacion_pinch salvo otra); devuelve su id."""
        msg = self.nuevo_waypoint(Waypoint.COMMAND_MOVE)
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, pos)
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = map(
            float, self.orientacion_pinch if ori is None else ori)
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

    def cerca_de(self, objetivo, ori=None, tol=None):
        """True si ik_nero va hacia `objetivo` con orientacion `ori` (orientacion_pinch por
        defecto) y ya esta a menos de tol_pos y tol_rot de esa pose."""
        if self.ik_state is None:
            return False

        t = self.ik_state.target
        objetivo_ik = (t.position.x, t.position.y, t.position.z)
        q_ik = np.array([t.orientation.x, t.orientation.y, t.orientation.z, t.orientation.w])
        q = np.array(self.orientacion_pinch if ori is None else ori, dtype=float)

        if math.dist(objetivo_ik, objetivo) > 1e-6:
            return False  # el estado corresponde a otra pose
        if abs(float(np.dot(q_ik, q))) < 0.9999 * np.linalg.norm(q_ik) * np.linalg.norm(q):
            return False  # misma posicion, otra orientacion (p. ej. el paso intermedio)

        tol = self.tol_pos if tol is None else tol
        return self.ik_state.error_pos < tol and self.ik_state.error_rot < self.tol_rot

    def al_bajar(self):
        """Siguiente fase con la pinza abajo."""
        self.cambiar_fase(VERIFICAR)

    def terminar(self, mensaje, aviso=False):
        (self.get_logger().warn if aviso else self.get_logger().info)(mensaje)
        self.fase = FIN

    def cierre_cb(self):
        """esperar_abajo: ordena el cierre latencia_cierre s antes de la llegada estimada."""
        if not self.esperar_abajo or self.fase != MEDIR or self.estimacion is None:
            return
        y, v, _ = self.estimacion
        if v < self.v_min:
            return
        restante = self.tiempo_hasta_intercepcion()
        if restante <= self.latencia_cierre:
            self.t_orden_bajada = time.monotonic()
            self.get_logger().info(
                f'Cerrando: cubo en y = {self.y_actual():.3f} m a {v:.3f} m/s, '
                f'llega en {restante:.3f} s (latencia_cierre {self.latencia_cierre:.3f} s).')
            self.cambiar_fase(BAJAR)   # la pinza ya esta abajo
            self.al_bajar()

    def rutina_cb(self):
        if self.fase == ESPERA:
            listo = (self.ik_state is not None
                     and suscritos(self, self.waypoint_topic, 'waypoint_manager')
                     and suscritos(self, '/commands/cancel_waypoint', 'waypoint_manager'))
            if listo and not self.en_pose_inicial():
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
                self.enviar_gripper(self.apertura_abierta)
                if np.linalg.norm(self.orientacion_aproximacion) > 0.5:
                    # Primero al sobrevuelo con la orientacion intermedia, luego girar ahi mismo
                    self.enviar_pose(self.sobrevuelo, self.orientacion_aproximacion)
                    self.get_logger().info(
                        f'Aproximacion con orientacion intermedia '
                        f'{np.round(self.orientacion_aproximacion, 4).tolist()}.')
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

        elif self.fase == SOBREVOLAR:
            abierta = self.apertura is not None and self.apertura >= self.umbral_abierto
            espera = self.objetivo if self.esperar_abajo else self.sobrevuelo
            if abierta and self.cerca_de(espera):
                self.get_logger().info('En posicion. Midiendo el cubo con el sensor...')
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
            restante = self.tiempo_hasta_intercepcion()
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
