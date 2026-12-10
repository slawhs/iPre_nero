#!/usr/bin/env python3
"""P3: interceptar el cubo en la cinta, agarrarlo y levantarlo.

Misma estimacion que P2 (interceptar_cubo.py): el sensor de proximidad da la
posicion y la velocidad del cubo, y la bajada se ordena para que la pinza llegue
cuando el cubo esta entre los dedos (y_encuentro = centro de la pinza). Despues
se cierra la pinza, se confirma el agarre por la apertura medida (se detiene en
el ancho del cubo) y se levanta.

  publica  /commands/waypoints       grupo2_interfaces/Waypoint  posicion y rpy (grados) del pinch_site o apertura
  publica  /commands/cancel_waypoint std_msgs/UInt16             cancelar un comando por id
  escucha  /proximity                sensor_msgs/Range           distancia al cubo
  escucha  /ik/state                 grupo2_interfaces/IKState   error de ik_nero respecto al objetivo
  escucha  /feedback/joint_states    sensor_msgs/JointState      apertura real

El cierre sobre el cubo nunca llega a la apertura pedida (el cubo lo frena), asi
que al confirmar el agarre se cancela por id: la pinza sigue apretando y
waypoint_manager pasa al levantamiento.

Fases: ESPERA -> SOBREVOLAR -> MEDIR -> BAJAR -> CERRAR -> LEVANTAR -> FIN
"""

import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

from grupo2_pkg.interceptar_cubo import BAJAR, FIN, InterceptarCubo
from sensor_msgs.msg import JointState

ESPERAR_CIERRE = 'esperar_cierre'

CERRAR = 'cerrar'
LEVANTAR = 'levantar'


class RecogerCubo(InterceptarCubo):
    def __init__(self, nombre='recoger_cubo'):
        super().__init__(
            nombre,
            y_encuentro=0.0,    # m, centro de la pinza
            t_bajada=0.65,      # s, bajada medida en simulacion
            margen=0.1,         # s
            y_max_medida=-0.06,  # m, desde aqui el dedo delantero tapa el cubo
        )
        p = {
            'apertura_cerrada': 0.0,      # m, orden de cierre
            'ancho_min': 0.03,            # m, apertura minima con el cubo entre los dedos
            'ancho_max': 0.05,            # m
            'estable': 0.005,             # m, variacion maxima de apertura en t_estable
            't_estable': 0.5,             # s
            'altura_levantar': 0.10,      # m
            'retraso_cierre': 0.0,        # s, espera abajo antes de cerrar (0 = cerrar al llegar)
            # El driver real a veces ignora una orden suelta de /control/joint_states: se repite
            # cada periodo_repetir_pinza s hasta que la pinza empieza a moverse (max t_repetir_pinza).
            'periodo_repetir_pinza': 0.04,  # s
            't_repetir_pinza': 2.0,         # s
        }
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        self.levantado = self.objetivo + np.array([0.0, 0.0, self.altura_levantar])
        self.pub_gripper_directo = self.create_publisher(JointState, '/control/joint_states', 10)
        self.orden_pinza = None     # orden directa en curso: [ancho, apertura_inicial, t0, t_ultimo, envios]
        self.create_timer(0.01, self.repetir_pinza_cb)
        self.historial_apertura = []
        self.t_cierre = None
        self.t_dedos = {}      # 'mueve' / 'toca': instante (monotonic) en que la apertura cruza cada umbral

    def joint_states_cb(self, msg):
        super().joint_states_cb(msg)
        # Latencia real del cierre, a la frecuencia de /feedback/joint_states: para ajustar
        # latencia_cierre con datos (orden -> los dedos tocan el cubo).
        if self.t_cierre is None or self.apertura is None:
            return
        ahora = time.monotonic()
        if 'mueve' not in self.t_dedos and self.apertura < self.apertura_abierta - 0.005:
            self.t_dedos['mueve'] = ahora
        if 'toca' not in self.t_dedos and self.apertura <= 2 * self.medio_cubo + 0.005:
            self.t_dedos['toca'] = ahora
            self.get_logger().info(
                f'Latencia del cierre: los dedos se mueven a los '
                f'{1000 * (self.t_dedos.get("mueve", ahora) - self.t_cierre):.0f} ms y llegan al '
                f'ancho del cubo ({100 * 2 * self.medio_cubo:.0f} cm) a los '
                f'{1000 * (ahora - self.t_cierre):.0f} ms (latencia_cierre = '
                f'{1000 * self.latencia_cierre:.0f} ms).')

    def pinza_directa(self, ancho):
        """Orden directa a la pinza (sin cola), repetida hasta que la pinza responde."""
        ahora = time.monotonic()
        self.orden_pinza = [float(ancho), self.apertura, ahora, ahora, 1]
        self.publicar_pinza(ancho)

    def publicar_pinza(self, ancho):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['gripper']
        msg.position = [float(ancho)]
        self.pub_gripper_directo.publish(msg)

    def repetir_pinza_cb(self):
        if self.orden_pinza is None:
            return
        ancho, inicial, t0, t_ultimo, envios = self.orden_pinza
        ahora = time.monotonic()
        # Responde: ya se movio 5 mm hacia la orden, o ya esta ahi.
        if self.apertura is not None and (
                abs(self.apertura - ancho) < 0.005
                or (inicial is not None and abs(self.apertura - inicial) > 0.005
                    and abs(self.apertura - ancho) < abs(inicial - ancho))):
            if envios > 1:
                self.get_logger().warn(
                    f'La pinza respondio tras {envios} envios de la orden ({1000 * (ahora - t0):.0f} ms): '
                    f'el driver ignoro {envios - 1}.')
            self.orden_pinza = None
            return
        if ahora - t0 > self.t_repetir_pinza:
            self.get_logger().error(
                f'La pinza no responde a la orden {100 * ancho:.1f} cm tras {envios} envios '
                f'({self.t_repetir_pinza:.1f} s).')
            self.orden_pinza = None
            return
        if ahora - t_ultimo >= self.periodo_repetir_pinza:
            self.publicar_pinza(ancho)
            self.orden_pinza[3] = ahora
            self.orden_pinza[4] += 1

    def al_bajar(self):
        if self.fase != BAJAR:
            return  # ya se ordeno el cierre (anticipado o al llegar)
        if self.retraso_cierre > 0.0:
            self.get_logger().info(f'Pinza abajo: cierro en {self.retraso_cierre:.2f} s.')
            self.cambiar_fase(ESPERAR_CIERRE)  # t0 = llegada abajo
            return
        self.cerrar()

    def cerrar(self):
        # Siempre directo al gripper (como hace waypoint_manager): por la cola, el cierre
        # esperaba a que waypoint_manager diera por terminada la bajada (~0.65 s extra en
        # el brazo real) y el cubo ya habia pasado.
        self.pinza_directa(self.apertura_cerrada)
        self.id_cierre = None
        self.historial_apertura = []
        self.t_cierre = time.monotonic()
        self.t_dedos = {}
        self.get_logger().info('Cerrando la pinza...')
        self.cambiar_fase(CERRAR)

    def agarre_estable(self):
        """True si la apertura lleva t_estable segundos quieta; devuelve tambien la apertura."""
        ahora = time.monotonic()
        self.historial_apertura.append((ahora, self.apertura))
        self.historial_apertura = [(t, a) for t, a in self.historial_apertura
                                   if ahora - t <= self.t_estable]
        if ahora - self.t0 < self.t_estable:
            return False
        aperturas = [a for _, a in self.historial_apertura]
        return max(aperturas) - min(aperturas) < self.estable

    def rutina_cb(self):
        if self.fase == ESPERAR_CIERRE:
            if time.monotonic() - self.t0 >= self.retraso_cierre:
                self.cerrar()
            return

        if self.fase == CERRAR:
            if self.apertura is None:
                return
            if self.apertura < self.ancho_min:
                self.terminar(
                    f'NO AGARRADO: la pinza cerro hasta {100 * self.apertura:.1f} cm sin cubo.',
                    aviso=True)
            elif self.agarre_estable() and self.apertura <= self.ancho_max:
                self.get_logger().info(
                    f'Cubo agarrado (apertura {100 * self.apertura:.1f} cm). Levantando...')
                if self.id_cierre is not None:
                    self.cancelar(self.id_cierre)
                self.enviar_pose(self.levantado)
                self.cambiar_fase(LEVANTAR)
            elif self.expirado():
                self.terminar('La pinza no termino de cerrar.', aviso=True)

        elif self.fase == LEVANTAR:
            if self.apertura is not None and self.apertura < self.ancho_min:
                self.terminar('NO LEVANTADO: el cubo se solto al subir.', aviso=True)
            elif self.cerca_de(self.levantado):
                self.terminar(
                    f'LEVANTADO: cubo sujeto {100 * self.altura_levantar:.0f} cm arriba '
                    f'(apertura {100 * self.apertura:.1f} cm).')
            elif self.expirado():
                self.terminar('No se alcanzo la altura de levantamiento.', aviso=True)

        elif self.fase != FIN:
            super().rutina_cb()


def main(args=None):
    rclpy.init(args=args)
    node = RecogerCubo()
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
