#!/usr/bin/env python3
"""Simulacion de cinta con seis cubos fisicos; solo repone al inicio de la via.
Reutiliza el sensor Range y el puente de articulaciones originales.
"""
import argparse
import threading
import time
import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from std_msgs.msg import UInt8
from rcl_interfaces.msg import SetParametersResult
from mujoco_viewer import MujocoBridge

# Mantener coherente con scene_nero_piramide_cinta.xml.
CINTA_X = -0.20
CINTA_Z = 0.064
CUBO = 0.05
Y_ENTRADA = -0.80
Y_FIN = -0.153  # limite del centro del cubo en la banda plana
VELOCIDAD = 0.04              # m/s, empezar lento; calibrar antes de subir a 0.08


# Respuesta a move_j como el brazo real (ver MujocoBridge): servo rigido y sin suavizado.
SERVO_REAL = 400.0
TAU_REAL = 0.0


class CintaPiramideBridge(MujocoBridge):
    def __init__(self, scene, velocidad, cinta_x=CINTA_X, cinta_z=CINTA_Z,
                 y_entrada=Y_ENTRADA, y_fin=Y_FIN):
        super().__init__(scene, 'control/joint_states', 'feedback/joint_states',
                         200.0, gravcomp=False,
                         servo_scale=SERVO_REAL, move_j_tau=TAU_REAL)
        self.velocidad = velocidad
        # Geometria de la cinta (por defecto la de scene_nero_piramide_cinta.xml).
        self.cinta_x, self.cinta_z = cinta_x, cinta_z
        self.y_entrada, self.y_fin = y_entrada, y_fin
        self.declare_parameter('velocidad_brazo', float(self.joint_speed))
        self.add_on_set_parameters_callback(self.velocidad_cb)
        self.siguiente = 1
        self.activo = None
        self.cubos = []
        for n in range(1, 7):
            b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f'piramide_cubo_{n}')
            j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f'piramide_free_{n}')
            if min(b, j) < 0:
                raise RuntimeError(f'Falta cubo {n}')
            self.cubos.append((b, int(self.model.jnt_qposadr[j]), int(self.model.jnt_dofadr[j])))
        self.pinch = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, 'pinch_site')
        if self.pinch < 0 or self.proximity.pub is None:
            raise RuntimeError('Falta pinch_site o proximity_site')
        # Primer modelo idealizado del sensor: rayo central, sin ecos del tablero.
        # En hardware se usa el URM37 real; no este ajuste de rayos.
        self.proximity.dirs_local = np.array([[0., 0., 1.]])
        self.pub_carga = self.create_publisher(UInt8, '/piramide/cubo_en_cinta', 10)
        self.create_subscription(UInt8, '/piramide/cargar_cinta', self.cargar, 10)
        self.get_logger().info(f'Cinta activa a {self.velocidad:.3f} m/s; espera carga 1..6.')
        # Verdad del sim: y del cubo cuando los dedos llegan al ancho del cubo.
        self.g_adr = int(self.model.jnt_qposadr[mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, 'gripper_joint1')])
        self.pinza_abierta = False

    def velocidad_cb(self, parametros):
        for p in parametros:
            if p.name == 'velocidad_brazo':
                if not isinstance(p.value, float) or not 0.1 <= p.value <= 1.2:
                    return SetParametersResult(successful=False, reason='Limite de simulacion: 0.1 a 1.2 rad/s')
        for p in parametros:
            if p.name == 'velocidad_brazo':
                with self._data_lock:
                    self.joint_speed = p.value
                self.get_logger().info(f'Velocidad del brazo: {p.value:.2f} rad/s')
        return SetParametersResult(successful=True)

    def cargar(self, msg):
        n = int(msg.data)
        if 1 <= n <= 6 and n == self.siguiente - 1:
            # Reintento del mismo cubo (no se agarro): vuelve a la entrada.
            self.siguiente -= 1
            self.activo = None
        if not 1 <= n <= 6 or n != self.siguiente:
            self.get_logger().warn(f'Carga rechazada: se esperaba cubo {self.siguiente}')
            return
        with self._data_lock:
            if self.activo is not None:
                b, _, _ = self.cubos[self.activo]
                p = self.data.xpos[b]
                if abs(p[0]-self.cinta_x) < 0.08 and self.y_entrada-0.072 < p[1] < self.y_fin+0.04:
                    self.get_logger().warn('Cinta ocupada; no se carga otro cubo.')
                    return
            b, a, v = self.cubos[n-1]
            entrada = np.array([self.cinta_x, self.y_entrada, self.cinta_z+CUBO/2+0.0005])
            if np.linalg.norm(self.data.site_xpos[self.pinch]-entrada) < 0.13:
                self.get_logger().warn('Pinza cerca de la entrada; carga rechazada.')
                return
            if any(np.linalg.norm(self.data.xpos[c]-entrada) < 0.075 for c, _, _ in self.cubos):
                self.get_logger().warn('Entrada ocupada; carga rechazada.')
                return
            self.data.qpos[a:a+3] = entrada
            self.data.qpos[a+3:a+7] = [1, 0, 0, 0]
            self.data.qvel[v:v+6] = 0
            self.data.qvel[v+1] = self.velocidad  # entrada sobre banda en marcha
            mujoco.mj_forward(self.model, self.data)
            self.activo = n-1
            self.siguiente += 1
        self.pub_carga.publish(UInt8(data=n))
        self.get_logger().info(f'CUBO {n} EN CINTA: avanzando por gravedad y contacto.')

    def step(self):
        with self._data_lock:
            self._advance_trajectory()
            # Banda idealizada: superficie de baja friccion y fuerza tangencial
            # suave. Solo el cubo activo, mientras se apoya en la banda.
            # No se fija el cubo a la pinza ni se teletransporta al destino.
            if self.activo is not None:
                b, _, v = self.cubos[self.activo]
                f = self.data.xfrc_applied[b]
                f[:] = 0
                p = self.data.xpos[b]
                if (abs(p[0]-self.cinta_x) < 0.05 and self.y_entrada-0.072 < p[1] < self.y_fin
                        and abs(p[2]-(self.cinta_z+CUBO/2)) < 0.009):
                    vel = self.data.qvel[v:v+3]
                    f[0] = np.clip(-2.0*vel[0], -0.035, 0.035)
                    f[1] = np.clip(2.0*(self.velocidad-vel[1]), -0.035, 0.035)
            ancho = 2.0 * float(self.data.qpos[self.g_adr])
            if ancho > 0.09:
                self.pinza_abierta = True
            elif self.pinza_abierta and ancho < CUBO + 0.004 and self.activo is not None:
                self.pinza_abierta = False
                p = self.data.xpos[self.cubos[self.activo][0]]
                pinch = self.data.site_xpos[self.pinch]
                self.get_logger().info(
                    f'VERDAD cubo {self.activo + 1}: dedos al ancho del cubo con el cubo en y = {p[1]:.4f}, '
                    f'pinza en y = {pinch[1]:.4f}: error {1000 * (p[1] - pinch[1]):+.1f} mm '
                    f'({"tarde" if p[1] > pinch[1] else "temprano"}).')
            mujoco.mj_step(self.model, self.data)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scene')
    parser.add_argument('--cube-speed', type=float, default=VELOCIDAD)
    # Geometria de la cinta; por defecto la de scene_nero_piramide_cinta.xml.
    parser.add_argument('--cinta-x', type=float, default=CINTA_X)
    parser.add_argument('--cinta-z', type=float, default=CINTA_Z)
    parser.add_argument('--y-entrada', type=float, default=Y_ENTRADA)
    parser.add_argument('--y-fin', type=float, default=Y_FIN)
    parser.add_argument('--ruido', default='', choices=['', 'real', 'alto'],
                        help='ruido del sensor: real (URM37 medido) o alto (peor que el real)')
    parser.add_argument('--proximity-site', default='proximity_site',
                        help='site del sensor simulado (p. ej. proximity_lateral_site)')
    args = parser.parse_args()
    if not 0.015 <= args.cube_speed <= 0.6:
        parser.error('cube-speed debe estar entre 0.015 y 0.6 m/s')
    # Sensor a 40 Hz, como el Arduino (por defecto el simulado va a 5 Hz).
    ruido = {
        # Medido en /proximity del URM37 real (bags del 10-12): ~1 mm, resolucion 1 mm,
        # picos de hasta 3 cm en ~0.4 % de las lecturas.
        'real': dict(noise_std=0.001, quant=0.001, spike_prob=0.005, spike_max=0.03,
                     dropout_prob=0.005, stamp_jitter=0.002),
        'alto': dict(noise_std=0.003, quant=0.001, spike_prob=0.03, spike_max=0.10,
                     dropout_prob=0.03, stamp_jitter=0.005),
    }.get(args.ruido, {})
    extra = [a for k, v in ruido.items() for a in ('-p', f'proximity.{k}:={v}')]
    rclpy.init(args=['--ros-args', '-p', f'proximity.site:={args.proximity_site}',
                     '-p', 'proximity.rate:=40.0', *extra])
    bridge = CintaPiramideBridge(args.scene, args.cube_speed, args.cinta_x, args.cinta_z,
                                 args.y_entrada, args.y_fin)
    spin = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
    spin.start()
    try:
        with mujoco.viewer.launch_passive(bridge.model, bridge.data) as viewer:
            sim_ref = bridge.data.time
            wall_ref = last_sync = time.perf_counter()
            while viewer.is_running() and rclpy.ok():
                bridge.step()
                now = time.perf_counter()
                if now-last_sync >= 1.0/60.0:
                    with bridge._data_lock:
                        viewer.sync()
                    last_sync = now
                ahead = (bridge.data.time-sim_ref)-(time.perf_counter()-wall_ref)
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -0.5:
                    sim_ref, wall_ref = bridge.data.time, time.perf_counter()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin.join(timeout=1.0)
        bridge.destroy_node()


if __name__ == '__main__':
    main()
