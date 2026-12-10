#!/usr/bin/env python3
"""Arma una piramide 3-2-1 con Waypoint e IKState (rama feat/ik_control).

No usa /proximity ni publica directamente a los motores. Todas las posiciones
son del pinch_site en base_link, en metros. Ajustar antes de usar hardware.
"""
import math
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from grupo2_interfaces.msg import IKState, Waypoint
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, UInt16


# ============================================================
# CONFIGURACION: EDITAR AQUI (metros, cuaterniones ROS x,y,z,w)
# ============================================================
LADO_CUBO = 0.050

RECOGIDA = (-0.350, -0.160, 0.025)

BASE_PIRAMIDE = (-0.360, 0.100, 0.025)

OFFSET_PINCH_Z = 0.030

SEPARACION = 0.0

Z_TRANSITO = 0.230

ALTURA_APROX = 0.040

PASO_VERTICAL = 0.020

# Orientacion del pinch_site (roll, pitch, yaw en grados, ejes fijos): pinza vertical.
RPY_ARRIBA = (90.0, 90.0, 0.0)

VIA_INICIAL = []
# Apertura total de los dedos (no apertura de cada dedo).
ABIERTO = 0.10
CERRADO = 0.0
ANCHO_MIN = 0.030
ANCHO_MAX = 0.070
T_ESTABLE = 0.5
VAR_ANCHO = 0.005
TIMEOUT_MOV = 25.0
TIMEOUT_PINZA = 8.0          # menor que 10 s por defecto del manager
TIMEOUT_FEEDBACK = 0.6

# Coordenadas independientes, faciles de cambiar sin tocar la rutina.
_x, _y, _z = BASE_PIRAMIDE
_d = LADO_CUBO + SEPARACION

DESTINOS = [
    (_x - _d,     _y, _z),                  # Cubo 1
    (_x,          _y, _z),                  # Cubo 2
    (_x + _d,     _y, _z),                  # Cubo 3
    (_x - _d / 2, _y, _z + LADO_CUBO),      # Cubo 4
    (_x + _d / 2, _y, _z + LADO_CUBO),      # Cubo 5
    (_x,          _y, _z + 2 * LADO_CUBO),  # Cubo 6
]
# Overrides por cubo (1..6) para corregir una pose sin cambiar las otras.
# Ejemplo: 4: {'destino': (-0.448, 0.100, 0.160), 'z_transito': 0.32}
# Los puntos de ida/vuelta son poses del pinch_site; se recorren en el orden dado.
# Se pueden indicar puntos (x,y,z) o (x,y,z,qx,qy,qz,qw).
AJUSTES = {
    1: {}, 2: {}, 3: {}, 4: {}, 5: {}, 6: {},
}
# Via inicial opcional para orientar la pinza lejos de la mesa.
# Ejemplo: VIA_INICIAL = [(-0.35, -0.08, 0.32)]
VIA_INICIAL = []


class ArmarPiramide(Node):
    def __init__(self):
        super().__init__('armar_piramide')
        self.primero = self.declare_parameter('primer_cubo', 1).value
        self.ultimo = self.declare_parameter('ultimo_cubo', 6).value
        self.pausa = self.declare_parameter('pausa_entre_cubos', True).value
        self.solo_movimientos = self.declare_parameter('solo_movimientos', False).value
        if not 1 <= self.primero <= self.ultimo <= 6:
            raise ValueError('Se requiere 1 <= primer_cubo <= ultimo_cubo <= 6')
        self.pub_wp = self.create_publisher(Waypoint, '/commands/waypoints', 10)
        self.pub_cancel = self.create_publisher(UInt16, '/commands/cancel_waypoint', 10)
        self.pub_stop = self.create_publisher(Empty, '/commands/estop', 10)
        self.create_subscription(IKState, '/ik/state', self.ik_cb, 10)
        self.create_subscription(JointState, '/feedback/joint_states', self.joints_cb, 10)
        self.create_subscription(Empty, '/piramide/continuar', self.continuar_cb, 10)
        self.create_subscription(Empty, '/commands/estop', self.stop_cb, 10)
        self.ik = None
        self.t_ik = -math.inf
        self.t_joints = -math.inf
        self.apertura = None
        self.t_apertura = -math.inf
        self.historial = deque()
        self.id_wp = 1000
        self.confirmado = False
        self.esperando = False
        self.detenido = False
        self.paso = 'inicio'
        self.orden_activa = False
        self.cargando = False

    def ik_cb(self, msg):
        self.ik = msg
        self.t_ik = time.monotonic()

    def joints_cb(self, msg):
        ahora = time.monotonic()
        if all(j in msg.name and msg.name.index(j) < len(msg.position)
               and math.isfinite(msg.position[msg.name.index(j)])
               for j in (f'joint{i}' for i in range(1, 8))):
            self.t_joints = ahora
        if 'gripper' in msg.name:
            i = msg.name.index('gripper')
            if i < len(msg.position) and math.isfinite(msg.position[i]):
                self.apertura = float(msg.position[i])
                self.t_apertura = ahora
                self.historial.append((ahora, self.apertura))
                while self.historial and ahora - self.historial[0][0] > T_ESTABLE + 0.15:
                    self.historial.popleft()

    def continuar_cb(self, _msg):
        if self.esperando:
            self.confirmado = True

    def stop_cb(self, _msg):
        self.detenido = True

    def feedback_ok(self):
        ahora = time.monotonic()
        return (ahora - self.t_ik < TIMEOUT_FEEDBACK
                and ahora - self.t_joints < TIMEOUT_FEEDBACK
                and (self.solo_movimientos or ahora - self.t_apertura < TIMEOUT_FEEDBACK))

    def esperar(self, condicion, timeout, descripcion, vigilar=True):
        fin = time.monotonic() + timeout
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.detenido:
                raise RuntimeError('Parada solicitada')
            if vigilar and not self.feedback_ok():
                raise RuntimeError('Feedback IK/articulaciones/pinza perdido')
            if vigilar and self.cargando:
                self.comprobar_agarre()
            if condicion():
                return
            if time.monotonic() >= fin:
                raise RuntimeError(f'Timeout: {descripcion}')
        raise RuntimeError('ROS finalizado')

    def esperar_estable(self, condicion, segundos, timeout, descripcion):
        inicio = None
        def estable():
            nonlocal inicio
            ahora = time.monotonic()
            if not condicion():
                inicio = None
                return False
            if inicio is None:
                inicio = ahora
            return ahora - inicio >= segundos
        self.esperar(estable, timeout, descripcion)

    def nuevo(self, comando):
        self.id_wp = self.id_wp % 65535 + 1
        msg = Waypoint()
        msg.id = self.id_wp
        msg.command = comando
        return msg

    def mover(self, pos, rpy, nombre):
        self.paso = nombre
        pos = tuple(map(float, pos))
        rpy = tuple(map(float, rpy))
        if len(pos) != 3 or len(rpy) != 3 or not all(map(math.isfinite, pos + rpy)):
            raise ValueError(f'Pose invalida: {nombre}')
        msg = self.nuevo(Waypoint.COMMAND_MOVE)
        msg.position.x, msg.position.y, msg.position.z = pos
        msg.roll, msg.pitch, msg.yaw = rpy
        ori = tuple(Rotation.from_euler('xyz', rpy, degrees=True).as_quat())   # x, y, z, w
        self.get_logger().info(f'id={msg.id} | {nombre} | XYZ={pos} | RPY={rpy} grados')
        t_envio = time.monotonic()
        self.pub_wp.publish(msg)
        self.orden_activa = True

        def alcanzado():
            if self.ik is None or self.t_ik <= t_envio:
                return False
            p, q = self.ik.target.position, self.ik.target.orientation
            if math.dist((p.x, p.y, p.z), pos) > 1e-6:
                return False
            if abs(sum(a*b for a, b in zip((q.x,q.y,q.z,q.w), ori))) < 1 - 1e-6:
                return False
            if self.ik.state == IKState.STATE_NOT_CONVERGED:
                raise RuntimeError(f'IK no converge en {nombre}: '
                                   f'error_pos={self.ik.error_pos:.4f}, '
                                   f'error_rot={self.ik.error_rot:.4f}')
            return self.ik.state == IKState.STATE_REACHED

        # El manager no ofrece ACK por id. Darle varios ciclos (20 Hz) para
        # consumir REACHED antes de enviar el siguiente comando.
        self.esperar_estable(alcanzado, 0.12, TIMEOUT_MOV, nombre)
        self.orden_activa = False

    def pinza(self, ancho, nombre, agarre=False):
        self.paso = nombre
        if self.solo_movimientos:
            self.get_logger().info(f'{nombre}: omitido en solo_movimientos')
            return
        msg = self.nuevo(Waypoint.COMMAND_GRIPPER)
        msg.gripper_width = float(ancho)
        self.historial.clear()
        self.get_logger().info(f'id={msg.id} | {nombre} | apertura={ancho:.3f} m')
        t_envio = time.monotonic()
        self.pub_wp.publish(msg)
        self.orden_activa = True
        if agarre:
            def cubo_sujeto():
                if self.t_apertura <= t_envio or self.apertura is None:
                    return False
                if self.apertura < ANCHO_MIN:
                    raise RuntimeError(f'Cierre sin cubo | Apertura medida: {self.apertura * 1000:.1f} mm')
                if not ANCHO_MIN <= self.apertura <= ANCHO_MAX:
                    return False
                h = [(t,a) for t,a in self.historial if t >= t_envio]
                if len(h) < 2 or h[-1][0] - h[0][0] < T_ESTABLE:
                    return False
                return max(a for _,a in h) - min(a for _,a in h) < VAR_ANCHO
            self.esperar(cubo_sujeto, TIMEOUT_PINZA, nombre)
            # Igual que recoger_cubo.py: cancelar SOLO la espera del cierre.
            # El gripper mantiene su orden anterior; no enviar apertura aqui.
            self.pub_cancel.publish(UInt16(data=msg.id))
            t_cancel = time.monotonic()
            self.esperar(lambda: time.monotonic() - t_cancel >= 0.20, 1.0, 'cancelar cierre')
        else:
            self.esperar_estable(lambda: self.t_apertura > t_envio and self.apertura is not None
                                 and abs(self.apertura - ancho) < 0.0018,
                                 0.15, TIMEOUT_PINZA, nombre)
        self.orden_activa = False

    def vertical(self, xy, z_desde, z_hasta, rpy, nombre):
        n = max(1, math.ceil(abs(z_hasta - z_desde) / PASO_VERTICAL))
        for i in range(1, n+1):
            z = z_desde + (z_hasta-z_desde)*i/n
            self.mover((*xy, z), rpy, f'{nombre} {i}/{n}')

    def vias(self, puntos, rpy, nombre):
        for i, punto in enumerate(puntos, 1):
            if len(punto) not in (3,6):
                raise ValueError('Via debe contener XYZ o XYZ + roll, pitch, yaw (grados)')
            self.mover(punto[:3], punto[3:] if len(punto)==6 else rpy, f'{nombre} {i}')

    def comprobar_agarre(self):
        if not self.solo_movimientos and (self.apertura is None or self.apertura < ANCHO_MIN
                                         or self.apertura > ANCHO_MAX):
            raise RuntimeError('Posible perdida del cubo: apertura fuera de rango')

    def confirmacion(self, texto):
        self.confirmado = False
        self.esperando = True
        self.get_logger().info(texto + ' | Esperando /piramide/continuar')
        try:
            self.esperar(lambda: self.confirmado, math.inf, 'confirmacion', vigilar=False)
        finally:
            self.esperando = False
        if not self.feedback_ok():
            raise RuntimeError('No hay feedback reciente al iniciar')

    def ciclo(self, numero):
        a = AJUSTES[numero]
        r = a.get('recogida', RECOGIDA)
        d = a.get('destino', DESTINOS[numero-1])
        rpy_r = a.get('rpy_recogida', RPY_ARRIBA)
        rpy_d = a.get('rpy_destino', RPY_ARRIBA)
        z_r = r[2] + a.get('offset_recogida_z', OFFSET_PINCH_Z)
        z_d = d[2] + a.get('offset_destino_z', OFFSET_PINCH_Z)
        z_t = a.get('z_transito', Z_TRANSITO)
        h = a.get('altura_aprox', ALTURA_APROX)
        if h <= 0 or z_t < max(z_r,z_d)+h or z_t < max(p[2] for p in DESTINOS)+OFFSET_PINCH_Z+h:
            raise ValueError('Altura de transito insuficiente para la piramide')
        self.get_logger().info(f'===== CUBO {numero}/6: {r} -> {d} =====')
        self.pinza(ABIERTO, 'abrir antes de recoger')
        self.vias(a.get('vias_recogida', []), rpy_r, 'via hacia recogida')
        self.mover((r[0],r[1],z_t), rpy_r, 'sobre recogida')
        self.mover((r[0],r[1],z_r+h), rpy_r, 'aproximacion recogida')
        self.vertical(r[:2], z_r+h, z_r, rpy_r, 'bajada recogida')
        self.pinza(CERRADO, 'cerrar sobre cubo', agarre=True)
        self.cargando = not self.solo_movimientos
        self.vertical(r[:2], z_r, z_r+h, rpy_r, 'levantar cubo')
        self.comprobar_agarre()
        self.mover((r[0],r[1],z_t), rpy_r, 'subir a transito')
        self.comprobar_agarre()
        self.vias(a.get('vias_cargado', []), rpy_r, 'via con cubo')
        self.mover((d[0],d[1],z_t), rpy_d, 'sobre destino')
        self.comprobar_agarre()
        self.mover((d[0],d[1],z_d+h), rpy_d, 'aproximacion destino')
        self.vertical(d[:2], z_d+h, z_d, rpy_d, 'bajada colocacion')
        self.comprobar_agarre()
        self.cargando = False
        self.pinza(ABIERTO, 'soltar cubo')
        self.vertical(d[:2], z_d, z_d+h, rpy_d, 'retirada vertical')
        self.mover((d[0],d[1],z_t), rpy_d, 'retirada a transito')
        self.vias(a.get('vias_retorno', []), rpy_d, 'via de retorno')
        self.get_logger().info(f'CUBO {numero} terminado')

    def run(self):
        self.get_logger().info('Esperando waypoint_manager, ik_nero y feedback...')
        self.esperar(lambda: self.feedback_ok() and self.pub_wp.get_subscription_count() > 0
                     and self.pub_cancel.get_subscription_count() > 0
                     and self.pub_stop.get_subscription_count() >= 2,
                     30.0, 'arranque', vigilar=False)
        self.confirmacion('Inicio: verifica mesa libre, poses y coloca el primer cubo')
        self.vias(VIA_INICIAL, RPY_ARRIBA, 'via inicial')
        for n in range(self.primero, self.ultimo+1):
            if n != self.primero and self.pausa:
                self.confirmacion(f'Coloca el cubo {n} en RECOGIDA y despeja la zona')
            self.ciclo(n)
        self.get_logger().info('RUTINA TERMINADA. No se envia retorno automatico a home.')

    def frenar(self):
        # Parada software compartida con IK y manager; no es parada fisica.
        if rclpy.ok():
            self.pub_stop.publish(Empty())
            fin = time.monotonic() + 0.2
            while rclpy.ok() and time.monotonic() < fin:
                rclpy.spin_once(self, timeout_sec=0.02)


def main(args=None):
    rclpy.init(args=args)
    node = None
    resultado = 0
    try:
        node = ArmarPiramide()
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
