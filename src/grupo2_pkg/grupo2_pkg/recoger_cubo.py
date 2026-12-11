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

from grupo2_pkg.interceptar_cubo import BAJAR, ESPERA, FIN, InterceptarCubo
from std_msgs.msg import Empty

ESPERAR_CIERRE = 'esperar_cierre'

CERRAR = 'cerrar'
LEVANTAR = 'levantar'
BAILAR = 'bailar'
REINICIAR = 'reiniciar'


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
            'apertura_cerrada': 0.035,    # m, orden de cierre (no hasta 0: el cubo de 5 cm lo frena antes)
            'margen_sin_cubo': 0.003,     # m, la pinza a menos de esto de apertura_cerrada = no hay cubo
            'ancho_min': 0.03,            # m, apertura minima con el cubo entre los dedos
            'ancho_max': 0.05,            # m
            'estable': 0.005,             # m, variacion maxima de apertura en t_estable
            't_estable': 0.5,             # s
            'altura_levantar': 0.10,      # m
            'retraso_cierre': 0.0,        # s, espera abajo antes de cerrar (0 = cerrar al llegar)
            # Festejo al levantar el cubo: un infinito (lemniscata) en el plano y-z alrededor
            # del punto levantado, por waypoints.
            'baile': False,
            'baile_ancho': 0.04,          # m, medio ancho del infinito (en y)
            'baile_alto': 0.02,           # m, medio alto de cada lazo (en z)
            'baile_puntos': 12,
            'baile_tol': 0.015,           # m, a esta distancia se cancela el punto y se manda el siguiente
                                          #    (sin parar en cada punto)
            'baile_giro': 8.0,            # grados, giro de la pinza ida y vuelta (yaw) durante el infinito
        }
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        self.levantado = self.objetivo + np.array([0.0, 0.0, self.altura_levantar])
        self.historial_apertura = []
        self.t_cierre = None
        # Espacio en la terminal de nero_base (abre la pinza) -> volver a esperar el siguiente cubo
        self.create_subscription(Empty, '/commands/pinza_abierta', self.reiniciar_cb, 10)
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

    def al_bajar(self):
        if self.fase != BAJAR:
            return  # ya se ordeno el cierre (anticipado o al llegar)
        if self.retraso_cierre > 0.0:
            self.get_logger().info(f'Pinza abajo: cierro en {self.retraso_cierre:.2f} s.')
            self.cambiar_fase(ESPERAR_CIERRE)  # t0 = llegada abajo
            return
        self.cerrar()

    def cerrar(self):
        # Por la cola, como el resto de los comandos: con esperar_abajo la cola ya esta
        # vacia (la bajada termino hace rato), asi que waypoint_manager lo ejecuta en el
        # siguiente ciclo (20 Hz) y es el quien reenvia la orden si el driver la ignora.
        self.id_cierre = self.enviar_gripper(self.apertura_cerrada)
        self.historial_apertura = []
        self.t_cierre = time.monotonic()
        self.t_dedos = {}
        self.get_logger().info('Cerrando la pinza...')
        self.cambiar_fase(CERRAR)

    def reiniciar_cb(self, _msg):
        """Se abrio la pinza a mano: se descarta lo que habia y se vuelve a esperar un cubo."""
        if self.fase in (ESPERA, REINICIAR):
            return   # aun no arranco, o ya se esta reiniciando
        self.get_logger().warn('Pinza abierta desde nero_base: reinicio, vuelvo a posicion y espero el siguiente cubo.')
        self.cancelar(0)   # vacia la cola de waypoint_manager
        self.reiniciar_medida()
        self.id_cierre = None
        self.t_cierre = None
        self.historial_apertura = []
        self.cambiar_fase(REINICIAR)

    def sin_cubo(self):
        """La pinza cerro sin cubo: bajo ancho_min, o llego a la apertura ordenada (nada la freno)."""
        return self.apertura is not None and (
            self.apertura < self.ancho_min
            or self.apertura <= self.apertura_cerrada + self.margen_sin_cubo)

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
        if self.fase == REINICIAR:
            # Un momento para que la cancelacion llegue antes que los waypoints nuevos
            if time.monotonic() - self.t0 >= 0.3:
                self.ir_a_posicion()
            return

        if self.fase == ESPERAR_CIERRE:
            if time.monotonic() - self.t0 >= self.retraso_cierre:
                self.cerrar()
            return

        if self.fase == CERRAR:
            if self.apertura is None:
                return
            if self.sin_cubo():
                self.terminar(
                    f'NO AGARRADO: la pinza cerro hasta {100 * self.apertura:.1f} cm sin cubo.',
                    aviso=True)
            elif self.agarre_estable() and self.apertura <= self.ancho_max:
                self.get_logger().info(
                    f'Cubo agarrado (apertura {100 * self.apertura:.1f} cm). Levantando...')
                self.cancelar(self.id_cierre)
                self.enviar_pose(self.levantado)
                self.cambiar_fase(LEVANTAR)
            elif self.expirado():
                self.terminar('La pinza no termino de cerrar.', aviso=True)

        elif self.fase == LEVANTAR:
            if self.sin_cubo():
                self.terminar('NO LEVANTADO: el cubo se solto al subir.', aviso=True)
            elif self.cerca_de(self.levantado):
                self.get_logger().info(
                    f'LEVANTADO: cubo sujeto {100 * self.altura_levantar:.0f} cm arriba '
                    f'(apertura {100 * self.apertura:.1f} cm).')
                if not self.baile:
                    self.terminar('Listo.')
                    return
                # Infinito: y = baile_ancho sin(s), z = baile_alto sin(2s); termina en el centro
                # y la pinza gira ida y vuelta (yaw) dos veces por vuelta
                s = np.linspace(0.0, 2 * np.pi, int(self.baile_puntos) + 1)[1:]
                rpy = np.array(self.rpy_pinch, dtype=float)
                self.puntos_baile = [
                    (self.levantado + np.array([0.0, self.baile_ancho * np.sin(k),
                                                self.baile_alto * np.sin(2 * k)]),
                     rpy + np.array([0.0, 0.0, self.baile_giro * np.sin(2 * k)]))
                    for k in s]
                self.get_logger().info('Bailando: un infinito con el cubo, girando la pinza.')
                self.id_baile = self.enviar_pose(*self.puntos_baile[0])
                self.cambiar_fase(BAILAR)
            elif self.expirado():
                self.terminar('No se alcanzo la altura de levantamiento.', aviso=True)

        elif self.fase == BAILAR:
            if self.cerca_de(self.puntos_baile[0][0], rpy=self.puntos_baile[0][1],
                             tol=self.baile_tol, tol_rot=0.2):
                self.puntos_baile.pop(0)
                if not self.puntos_baile:
                    self.terminar('LEVANTADO y bailado.')
                    return
                # Sin esperar a que waypoint_manager de el punto por alcanzado: se pasa de largo
                self.cancelar(self.id_baile)
                self.id_baile = self.enviar_pose(*self.puntos_baile[0])
                self.t0 = time.monotonic()
            elif self.expirado():
                self.terminar('El baile no termino (punto inalcanzable?). El cubo sigue agarrado.')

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
