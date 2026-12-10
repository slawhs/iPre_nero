#!/usr/bin/env python3
"""Piramide desde cinta: intercepcion P3 + agarre vertical directo + piramide validada.

El sensor solo decide cuando bajar; la IK, el manager y el agarre se reutilizan.
No publica comandos articulares ni controla la cinta fisica. La carga automatica
es EXCLUSIVAMENTE para el simulador nuevo (simular_cinta:=true).
"""
import math
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Range
from std_msgs.msg import UInt8
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from grupo2_pkg.interceptar_cubo import InterceptarCubo, suscritos
from grupo2_pkg import armar_piramide as pir

# ============================================================
# CONFIGURACION DE LA CINTA. Todo en base_link, metros y segundos.
# Los destinos, tamano de cubo y agarre vertical siguen en armar_piramide.py.
# ============================================================
CINTA_X = -0.20
CINTA_Z = 0.064

Y_ENCUENTRO = -0.35
SENSOR_Y = -0.9885

OFFSET_CINTA_XY = (0.0, 0.0)

Z_TRANSITO_CINTA = 0.230
ALTURA_SOBREVUELO = 0.050

T_BAJADA = 3.0
MARGEN = 0.30

Y_MAX_MEDIDA = Y_ENCUENTRO - 0.04

RPY_CINTA = (0.0, 90.0, 0.0)   # grados (roll, pitch, yaw)
VENTANA = 1.0
MIN_MUESTRAS = 4
V_MIN = 0.01
V_MAX = 0.25
ATIPICO = 0.03
MAX_EDAD = 0.65
TIMEOUT_CUBO = 45.0
# Mantener RPY_ARRIBA tanto en cinta como durante el apilamiento.
VIAS_CINTA = []

VIAS_A_PIRAMIDE = [
    (-0.35, -0.16, 0.23, *pir.RPY_ARRIBA),
]


# Limites del seguidor articular de MuJoCo (rad/s). No se aplican al robot real.
VELOCIDAD_RAPIDA = 1.2
VELOCIDAD_PRECISION = 0.8


class ArmarPiramideCinta(pir.ArmarPiramide):
    # Reutiliza literalmente el ajuste de velocidad robusto de P2/P3.
    ajustar = InterceptarCubo.ajustar

    def __init__(self):
        super().__init__()
        p = {'simular_cinta': False, 'cinta_x': CINTA_X,
             'cinta_z': CINTA_Z, 'sensor_y': SENSOR_Y,
             'y_encuentro': Y_ENCUENTRO, 't_bajada': T_BAJADA,
             'margen': MARGEN, 'altura_sobrevuelo': ALTURA_SOBREVUELO,
             'y_max_medida': Y_MAX_MEDIDA}
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        if not all(math.isfinite(v) for v in (self.cinta_x, self.cinta_z,
                    self.sensor_y, self.y_encuentro, self.t_bajada,
                    self.margen, self.altura_sobrevuelo, self.y_max_medida)):
            raise ValueError('Parametros de cinta no finitos')
        if self.t_bajada <= 0 or self.margen < 0 or self.altura_sobrevuelo <= 0:
            raise ValueError('Tiempo y altura de aproximacion invalidos')
        if not self.sensor_y < self.y_max_medida < self.y_encuentro:
            raise ValueError('Se requiere sensor_y < y_max_medida < y_encuentro')
        self.min_muestras = MIN_MUESTRAS
        self.atipico = ATIPICO
        self.muestras = deque()
        self.estimacion = None
        self.midiendo = False
        self.create_subscription(Range, '/proximity', self.proximity_cb, 10)
        self.cubo_cargado = 0
        if self.simular_cinta:
            self.cli_velocidad = self.create_client(SetParameters, '/mujoco_bridge/set_parameters')
            self.pub_carga = self.create_publisher(UInt8, '/piramide/cargar_cinta', 10)
            self.create_subscription(UInt8, '/piramide/cubo_en_cinta', self.carga_cb, 10)

    def cambiar_velocidad_sim(self, velocidad):
        if not self.simular_cinta:
            return
        self.esperar(self.cli_velocidad.service_is_ready, 5.0, 'servicio de velocidad MuJoCo')
        req = SetParameters.Request()
        req.parameters = [Parameter('velocidad_brazo', value=float(velocidad)).to_parameter_msg()]
        future = self.cli_velocidad.call_async(req)
        self.esperar(future.done, 5.0, 'confirmacion de velocidad MuJoCo')
        respuesta = future.result()
        if respuesta is None or len(respuesta.results) != 1 or not respuesta.results[0].successful:
            raise RuntimeError('MuJoCo no confirmo el cambio de velocidad')

    def carga_cb(self, msg):
        self.cubo_cargado = int(msg.data)

    def proximity_cb(self, msg):
        if not self.midiendo or not (msg.min_range < msg.range < msg.max_range):
            return
        y = self.sensor_y + float(msg.range) + pir.LADO_CUBO / 2.0
        if not math.isfinite(y) or y > self.y_max_medida:
            return
        # Reloj monotono local: no depender de que el Arduino use el reloj ROS.
        t = time.monotonic()
        self.muestras.append((t, y))
        while self.muestras and t - self.muestras[0][0] > VENTANA:
            self.muestras.popleft()
        self.estimacion = self.ajustar()

    def esperar_cubo(self, numero):
        self.paso = 'medicion en cinta'
        self.muestras.clear()
        self.estimacion = None
        self.midiendo = True
        self.get_logger().info('Pinza sobre la cinta. Esperando cubo en /proximity.')
        try:
            if self.simular_cinta:
                self.cubo_cargado = 0
                self.esperar(lambda: self.pub_carga.get_subscription_count() > 0,
                             5.0, 'simulador de cinta')
                self.pub_carga.publish(UInt8(data=numero))
                self.esperar(lambda: self.cubo_cargado == numero, 5.0, 'carga en cinta')

            def momento():
                if self.estimacion is None:
                    return False
                y, v, t = self.estimacion
                edad = time.monotonic() - t
                if edad > MAX_EDAD or not V_MIN <= v <= V_MAX:
                    return False
                restante = (self.y_encuentro - y) / v - edad
                if restante < -0.05:
                    raise RuntimeError('El cubo paso antes de poder interceptarlo')
                return restante <= self.t_bajada + self.margen

            self.esperar(momento, TIMEOUT_CUBO, 'cubo en cinta')
            y, v, t = self.estimacion
            restante = (self.y_encuentro - y) / v - (time.monotonic() - t)
            llegada = time.monotonic() + restante
            self.get_logger().info(f'Intercepcion: v={v:.3f} m/s, llegada en {restante:.2f} s')
            return llegada, v
        finally:
            self.midiendo = False

    def desde_cinta(self, numero):
        rpy = RPY_CINTA
        centro = (self.cinta_x, self.y_encuentro, self.cinta_z + pir.LADO_CUBO / 2.0)
        p = (centro[0] + OFFSET_CINTA_XY[0],
             centro[1] + OFFSET_CINTA_XY[1],
             centro[2] + pir.OFFSET_PINCH_Z)
        z = Z_TRANSITO_CINTA
        hover = p[2] + self.altura_sobrevuelo
        if z < hover or z < max(d[2] for d in pir.DESTINOS) + pir.OFFSET_PINCH_Z + pir.ALTURA_APROX:
            raise ValueError('Revisar Z_TRANSITO_CINTA: falta holgura en cinta o piramide')
        self.cambiar_velocidad_sim(VELOCIDAD_RAPIDA)
        self.pinza(pir.ABIERTO, 'abrir para cinta')
        self.vias(VIAS_CINTA, rpy, 'via hacia cinta')
        self.mover((*p[:2], z), rpy, 'transito sobre cinta')
        self.mover((*p[:2], hover), rpy, 'sobrevuelo cinta')
        if not self.solo_movimientos:
            llegada, v = self.esperar_cubo(numero)
        t0 = time.monotonic()
        # UNA orden de bajada, como P3. No subdividir: cambiaria el tiempo.
        self.mover(p, rpy, 'bajada sincronizada cinta')
        duracion = time.monotonic() - t0
        self.get_logger().info(f'Bajada real: {duracion:.2f} s (t_bajada={self.t_bajada:.2f})')
        if not self.solo_movimientos:
            # Si llegamos pronto, esperar a que se aproxime el cubo antes de cerrar.
            # No usar nuevas lecturas: la pinza puede ocultar el eco.
            restante = llegada - time.monotonic()
            self.get_logger().info(f'Prediccion al bajar: y={self.y_encuentro-restante*v:.3f} m')
            if restante > 0:
                self.esperar(lambda: time.monotonic() >= llegada - 0.10,
                             max(1.0, restante + 0.5), 'llegada al centro')
        self.pinza(pir.CERRADO, 'cerrar en cinta', agarre=True)
        self.cargando = not self.solo_movimientos
        self.mover((*p[:2], z), rpy, 'levantar de cinta')
        self.comprobar_agarre()

        # Colocar directamente, conservando la orientacion vertical y los
        # ajustes por cubo de la rutina ya probada.
        a = pir.AJUSTES[numero]
        d = a.get('destino', pir.DESTINOS[numero-1])
        rpy_d = a.get('rpy_destino', pir.RPY_ARRIBA)
        z_d = d[2] + a.get('offset_destino_z', pir.OFFSET_PINCH_Z)
        z_t = a.get('z_transito', pir.Z_TRANSITO)
        h = a.get('altura_aprox', pir.ALTURA_APROX)
        if h <= 0 or z_t < max(z_d+h, max(v[2] for v in pir.DESTINOS)+pir.OFFSET_PINCH_Z+h):
            raise ValueError('Altura de transito insuficiente para apilar')
        self.vias(VIAS_A_PIRAMIDE, rpy, 'via desde cinta')
        self.vias(a.get('vias_cargado', []), rpy, 'via con cubo')
        self.mover((*d[:2], z_t), rpy_d, 'sobre destino')
        self.comprobar_agarre()
        self.cambiar_velocidad_sim(VELOCIDAD_PRECISION)
        self.mover((*d[:2], z_d+h), rpy_d, 'aproximacion destino')
        self.vertical(d[:2], z_d+h, z_d, rpy_d, 'bajada colocacion')
        self.comprobar_agarre()
        self.cargando = False
        self.pinza(pir.ABIERTO, 'soltar cubo')
        self.mover((*d[:2], z_d+h), rpy_d, 'retirada vertical')
        self.cambiar_velocidad_sim(VELOCIDAD_RAPIDA)
        self.mover((*d[:2], z_t), rpy_d, 'retirada a transito')
        self.vias(a.get('vias_retorno', []), rpy_d, 'via de retorno')
        self.get_logger().info(f'CUBO {numero} terminado')

    def run(self):
        self.get_logger().info('Esperando waypoint_manager, ik_nero y feedback...')
        # Por nombre de nodo: el ros2 bag record de la rutina tambien cuenta como suscriptor.
        self.esperar(lambda: self.feedback_ok()
                     and suscritos(self, '/commands/waypoints', 'waypoint_manager')
                     and suscritos(self, '/commands/cancel_waypoint', 'waypoint_manager')
                     and suscritos(self, '/commands/estop', 'waypoint_manager', 'ik_nero'),
                     30.0, 'arranque', vigilar=False)
        if self.simular_cinta and not self.solo_movimientos and self.primero != 1:
            raise ValueError('La escena nueva comienza con el cubo 1; reiniciar simulacion')
        self.confirmacion('Inicio: despejar cinta y piramide')
        for n in range(self.primero, self.ultimo+1):
            if n != self.primero and self.pausa:
                self.confirmacion(f'Preparar siguiente cubo {n}; esperar mensaje de sobrevuelo')
            self.get_logger().info(f'===== CUBO {n}/6 DESDE CINTA =====')
            self.desde_cinta(n)
        self.get_logger().info('RUTINA DE CINTA Y PIRAMIDE TERMINADA')


def main(args=None):
    rclpy.init(args=args)
    node = None
    resultado = 0
    try:
        node = ArmarPiramideCinta()
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        resultado = 130
        if node is not None and rclpy.ok():
            node.frenar()
    except Exception as exc:
        resultado = 1
        if node is not None:
            node.get_logger().error(f'RUTINA ABORTADA | paso: {node.paso} | {exc}')
            node.frenar()
        else:
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return resultado


if __name__ == '__main__':
    raise SystemExit(main())
