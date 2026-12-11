#!/usr/bin/env python3
"""Piramide 3-2-1 con cubos recogidos de la cinta, uno a uno, con el sensor real.

Cada cubo se recoge exactamente como recoger_cubo (hereda de RecogerCubo): la pinza
espera abierta en el punto de agarre, el sensor de proximidad mide el cubo y el
cierre se ordena latencia_cierre s antes de su llegada (con la calibracion de
calibrar_agarre si usar_calibracion). Despues lo lleva a su lugar de la piramide,
lo suelta y vuelve a esperar el siguiente cubo en el punto de agarre.

Piramide del lado del brazo (x mas cerca de 0 que la cinta, y > 0), con las filas a
lo largo de y: los dedos van a lo largo de x y no tocan a los cubos vecinos. Todos
los lugares quedan en y > y_max_medida: el sensor los ignora aunque los vea.

    capa 3            6
    capa 2         4     5             (y crece hacia la derecha)
    capa 1      1     2     3

Si un cubo no se agarra (o el cubo paso antes de tiempo, o se cae al subir), la pinza
se abre, vuelve al punto de agarre y espera otra vez el MISMO cubo.

  publica  /commands/waypoints, /commands/cancel_waypoint, /control/joint_states (pinza)
  escucha  /proximity, /ik/state, /feedback/joint_states

Fases por cubo: MEDIR -> BAJAR -> CERRAR -> LEVANTAR -> COLOCAR -> (siguiente) MEDIR
"""

import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import UInt8

from grupo2_pkg.interceptar_cubo import FIN, MEDIR
from grupo2_pkg.recoger_cubo import LEVANTAR, RecogerCubo

COLOCAR = 'colocar'      # secuencia de pasos hacia la piramide y vuelta
REINTENTAR = 'reintentar'


class ArmarPiramideSensor(RecogerCubo):
    def __init__(self):
        super().__init__('armar_piramide_sensor')
        p = {
            'base_piramide': [-0.18, 0.30],   # m, (x, y) del cubo central de la capa 1
            'lado_cubo': 0.05,                # m
            'separacion': 0.01,               # m de hueco entre cubos vecinos de una capa
            'altura_cinta': 0.07,             # m, superficie de la cinta sobre el suelo
            'suelo_z': 0.0,                   # m, z del suelo (donde se apoya la piramide)
            'z_transito': 0.25,               # m, altura de pinza para ir y volver
            'altura_aprox': 0.05,             # m sobre el lugar antes de bajar a soltar
            # Las puntas de los dedos bajan 38 mm bajo el pinch_site (modelo MuJoCo); con el
            # agarre en la cinta quedan ~8 mm bajo la base del cubo. Al soltar, las puntas
            # quedan holgura_dedos sobre el apoyo (suelo o capa de abajo) y el cubo cae lo que falte.
            'dedos_bajo_pinch': 0.038,        # m
            'holgura_dedos': 0.005,           # m
            'tol_colocar': 0.005,             # m, error de pinza para soltar
            # Se suma a la z de soltado de TODOS los cubos (todas las capas). Para corregir
            # un empuje contra el apoyo sin tocar la geometria declarada: si hace falta un
            # valor estable, el numero que de verdad esta mal es suelo_z, altura_cinta o el
            # punto de agarre (objetivo_pinch).
            'altura_soltado': 0.0,            # m
            'primer_cubo': 1,
            'ultimo_cubo': 6,
            'max_reintentos': 5,              # seguidos sobre el mismo cubo antes de detenerse
            # Solo simulacion (simulacion_piramide_sensor.launch.py): pide cada cubo a
            # mujoco_piramide_cinta.py por /piramide/cargar_cinta. En el brazo real, false.
            'simular_cinta': False,
        }
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        if not 1 <= self.primer_cubo <= self.ultimo_cubo <= 6:
            raise ValueError('Se requiere 1 <= primer_cubo <= ultimo_cubo <= 6')
        self.cubo = self.primer_cubo
        self.secuencia = []
        self.i_paso = 0
        self.paso_enviado = False
        self.cargando = False
        self.reintentos = 0
        self.pub_carga = self.create_publisher(UInt8, '/piramide/cargar_cinta', 10)
        # Pinza respecto al centro del cubo, la misma con que se agarra en la cinta.
        self.pinza_sobre_centro = self.objetivo[2] - (self.altura_cinta + self.lado_cubo / 2)
        self.lugares = self.calcular_lugares()
        self.get_logger().info(
            f'Piramide: cubos {self.primer_cubo}..{self.ultimo_cubo}, lado {100 * self.lado_cubo:.1f} cm, '
            f'base en {self.base_piramide}. Lugares (centro): '
            + ', '.join(f'{n}:{np.round(c, 3).tolist()}' for n, c in self.lugares.items()))
        # Un eco en la cara mas cercana de la piramide se leeria como un cubo con centro en
        # cara + medio_cubo; por encima de y_max_medida la rutina lo ignora.
        cara = min(c[1] for c in self.lugares.values()) - self.lado_cubo / 2
        if cara + self.medio_cubo <= self.y_max_medida:
            self.get_logger().warn(
                f'La piramide llega a y = {cara:.3f}: un eco suyo se leeria en y = '
                f'{cara + self.medio_cubo:.3f} <= y_max_medida {self.y_max_medida:.3f} y podria tomarse '
                f'por un cubo. Mueve base_piramide hacia +y.')

    def calcular_lugares(self):
        x0, y0 = self.base_piramide
        L = self.lado_cubo
        d = L + self.separacion            # paso entre centros de una capa
        z1 = self.suelo_z + L / 2
        return {
            1: np.array([x0, y0 - d, z1]),
            2: np.array([x0, y0, z1]),
            3: np.array([x0, y0 + d, z1]),
            4: np.array([x0, y0 - d / 2, z1 + L]),
            5: np.array([x0, y0 + d / 2, z1 + L]),
            6: np.array([x0, y0, z1 + 2 * L]),
        }

    # ---------------- secuencias ----------------

    def iniciar_secuencia(self, pasos, fase):
        """pasos: ('pose', pos, tol) | ('pinza', ancho). Se envian de a uno al terminar el anterior."""
        self.secuencia = pasos
        self.i_paso = 0
        self.paso_enviado = False
        self.cambiar_fase(fase)

    def avanzar_secuencia(self):
        """True cuando la secuencia termino."""
        if self.i_paso >= len(self.secuencia):
            return True
        paso = self.secuencia[self.i_paso]
        if not self.paso_enviado:
            if paso[0] == 'pose':
                self.enviar_pose(paso[1])
            else:
                # Por la cola, como el cierre: waypoint_manager reenvia la orden si el driver la ignora.
                self.enviar_gripper(paso[1])
                if paso[1] >= self.umbral_abierto:
                    self.cargando = False
            self.paso_enviado = True
            self.t0 = time.monotonic()
            return False
        if paso[0] == 'pose':
            hecho = self.cerca_de(paso[1], tol=paso[2])
        else:
            hecho = self.apertura is not None and self.apertura >= self.umbral_abierto
        if hecho:
            self.i_paso += 1
            self.paso_enviado = False
        elif self.expirado():
            self.terminar_rutina(f'Paso {self.i_paso} de la secuencia ({paso[0]}) sin terminar en '
                                 f'{self.timeout:.0f} s. Rutina detenida.')
        return False

    def pasos_vuelta(self):
        """Del transito al punto de agarre con la pinza abierta (camino validado en la IK)."""
        return [('pose', self.sobrevuelo, self.tol_pos), ('pose', self.objetivo, self.tol_pos)]

    def altura_soltar(self, n):
        """z de la pinza al soltar el cubo n y caida del cubo hasta su apoyo."""
        c = self.lugares[n]
        apoyo = c[2] - self.lado_cubo / 2                    # suelo o techo de la capa de abajo
        z = max(c[2] + self.pinza_sobre_centro, apoyo + self.dedos_bajo_pinch + self.holgura_dedos)
        z = z + self.altura_soltado
        caida = z - (c[2] + self.pinza_sobre_centro)
        return z, caida

    def pasos_colocar(self, n):
        c = self.lugares[n]
        z, caida = self.altura_soltar(n)
        self.get_logger().info(f'Cubo {n}: suelto con la pinza en z = {z:.3f} (cae {1000 * caida:.0f} mm).')
        lugar = np.array([c[0], c[1], z])
        arriba = lugar + [0.0, 0.0, self.altura_aprox]
        transito = np.array([c[0], c[1], self.z_transito])
        return [('pose', transito, self.tol_pos),
                ('pose', arriba, self.tol_pos),
                ('pose', lugar, self.tol_colocar),
                ('pinza', self.apertura_abierta),
                ('pose', arriba, self.tol_pos),
                ('pose', transito, self.tol_pos)] + self.pasos_vuelta()

    # ---------------- control ----------------

    def terminar_rutina(self, mensaje):
        self.get_logger().error(mensaje)
        self.fase = FIN

    def terminar(self, mensaje, aviso=False):
        """Un fallo de agarre no termina la piramide: se reintenta el mismo cubo."""
        if not aviso or self.fase == FIN:
            return super().terminar(mensaje, aviso)
        self.get_logger().warn(f'Cubo {self.cubo}: {mensaje}')
        self.reintentos += 1
        if self.reintentos > self.max_reintentos:
            return self.terminar_rutina(
                f'{self.max_reintentos} reintentos seguidos con el cubo {self.cubo}. Rutina detenida.')
        self.get_logger().warn(f'Reintento del cubo {self.cubo}: abro la pinza y vuelvo al punto de agarre.')
        self.cargando = False
        if getattr(self, 'id_cierre', None) is not None:
            # Un cierre que no llego a su apertura sigue activo en waypoint_manager: la
            # apertura del reintento esperaria detras de el.
            self.cancelar(self.id_cierre)
            self.id_cierre = None
        self.iniciar_secuencia([('pinza', self.apertura_abierta)] + self.pasos_vuelta(), REINTENTAR)

    def reiniciar_cb(self, _msg):
        """La piramide no se reinicia con la pinza (Espacio en nero_base solo abre la pinza)."""
        return

    def esperar_cubo(self):
        self.reiniciar_medida()
        self.t_cierre = None
        self.cambiar_fase(MEDIR)
        self.get_logger().info(
            f'===== CUBO {self.cubo}/{self.ultimo_cubo}: pinza abierta en el punto de agarre. '
            f'Pon el cubo en la cinta. =====')
        self.pedir_cubo_sim()

    def pedir_cubo_sim(self):
        if self.simular_cinta:
            self.pub_carga.publish(UInt8(data=int(self.cubo)))
            self.get_logger().info(f'(sim) cubo {self.cubo} pedido a la cinta simulada.')

    def rutina_cb(self):
        if self.fase == FIN:
            return

        if self.fase == LEVANTAR and self.cerca_de(self.levantado):
            if self.sin_cubo():
                self.terminar('NO LEVANTADO: el cubo se solto al subir.', aviso=True)
                return
            self.get_logger().info(
                f'Cubo {self.cubo} levantado (apertura {100 * self.apertura:.1f} cm). '
                f'Al lugar {self.cubo} de la piramide {np.round(self.lugares[self.cubo], 3).tolist()}.')
            self.cargando = True
            self.iniciar_secuencia(self.pasos_colocar(self.cubo), COLOCAR)
            return

        if self.fase == COLOCAR:
            if self.cargando and self.sin_cubo():
                # Se cayo en el camino: no se sabe donde quedo.
                self.cargando = False
                self.get_logger().warn(
                    f'Cubo {self.cubo} se solto camino a la piramide. Vuelvo a esperarlo en la cinta.')
                self.iniciar_secuencia(
                    [('pinza', self.apertura_abierta),
                     ('pose', np.array([*self.objetivo[:2], self.z_transito]), self.tol_pos)]
                    + self.pasos_vuelta(), REINTENTAR)
                return
            if self.avanzar_secuencia():
                self.get_logger().info(f'CUBO {self.cubo} colocado.')
                self.reintentos = 0
                if self.cubo >= self.ultimo_cubo:
                    self.get_logger().info('PIRAMIDE TERMINADA.')
                    self.fase = FIN
                    return
                self.cubo += 1
                self.esperar_cubo()
            return

        if self.fase == REINTENTAR:
            if self.avanzar_secuencia():
                self.esperar_cubo()
            return

        prev = self.fase
        super().rutina_cb()
        if prev != MEDIR and self.fase == MEDIR and self.cubo == self.primer_cubo:
            self.get_logger().info(
                f'===== CUBO {self.cubo}/{self.ultimo_cubo}: pon el cubo en la cinta. =====')
            self.pedir_cubo_sim()


def main(args=None):
    rclpy.init(args=args)
    node = ArmarPiramideSensor()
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
