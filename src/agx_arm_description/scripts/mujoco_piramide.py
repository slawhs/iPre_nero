#!/usr/bin/env python3
"""Visor de piramide. Reutiliza MujocoBridge, sin sensor ni cinta.
La escena compensa la gravedad solo en el robot. No se fija ningun cubo a la pinza.
El topic de carga solo repone cubos en simulacion, uno por uno, a peticion manual.
"""
import argparse
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from std_msgs.msg import UInt8

from mujoco_viewer import MujocoBridge

RECOGIDA = np.array([-0.35, -0.16, 0.0255])


class PiramideBridge(MujocoBridge):
    def __init__(self, scene):
        super().__init__(scene, 'control/joint_states', 'feedback/joint_states',
                         200.0, gravcomp=False,
                         servo_scale=400.0, move_j_tau=0.0)  # responde a move_j como el brazo real
        self.next_cube = 2  # El primero ya esta en la mesa.
        self.cube_ids = []
        self.cube_joints = []
        for n in range(1, 7):
            b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY,
                                  f'piramide_cubo_{n}')
            j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT,
                                  f'piramide_free_{n}')
            if min(b, j) < 0:
                raise RuntimeError(f'Falta el cubo {n} en la escena')
            self.cube_ids.append(b)
            self.cube_joints.append(j)
        self.pinch = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, 'pinch_site')
        if self.pinch < 0:
            raise RuntimeError('Falta pinch_site')
        self.load_sub = self.create_subscription(UInt8, '/piramide/cargar_cubo',
                                                 self.load_cube, 10)
        self.get_logger().info('Piramide: cubo 1 listo; cargar 2..6 por /piramide/cargar_cubo.')

    def load_cube(self, msg):
        n = int(msg.data)
        if not 2 <= n <= 6 or n != self.next_cube:
            self.get_logger().warn(f'Carga rechazada: siguiente cubo esperado {self.next_cube}.')
            return
        with self._data_lock:
            # Evitar reponer si la pinza sigue cerca o hay otro cubo en recogida.
            if np.linalg.norm(self.data.site_xpos[self.pinch] - RECOGIDA) < 0.13:
                self.get_logger().warn('Carga rechazada: pinza cerca de recogida.')
                return
            for b in self.cube_ids:
                p = self.data.xpos[b]
                if np.linalg.norm(p[:2] - RECOGIDA[:2]) < 0.065 and abs(p[2] - RECOGIDA[2]) < 0.06:
                    self.get_logger().warn('Carga rechazada: recogida ocupada.')
                    return
            j = self.cube_joints[n-1]
            a = int(self.model.jnt_qposadr[j])
            v = int(self.model.jnt_dofadr[j])
            # Reposiciona exclusivamente el cubo nuevo, no los ya colocados.
            self.data.qpos[a:a+3] = RECOGIDA
            self.data.qpos[a+3:a+7] = [1, 0, 0, 0]  # MuJoCo: wxyz
            self.data.qvel[v:v+6] = 0
            mujoco.mj_forward(self.model, self.data)
            self.next_cube += 1
        self.get_logger().info(f'CUBO {n} CARGADO en recogida. Ya puedes continuar.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scene')
    args = parser.parse_args()
    rclpy.init(args=[])
    bridge = PiramideBridge(args.scene)
    spin = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
    spin.start()
    try:
        with mujoco.viewer.launch_passive(bridge.model, bridge.data) as viewer:
            sim_ref = bridge.data.time
            wall_ref = last_sync = time.perf_counter()
            while viewer.is_running() and rclpy.ok():
                bridge.step()
                now = time.perf_counter()
                if now - last_sync >= 1.0 / 60.0:
                    viewer.sync()
                    last_sync = now
                ahead = (bridge.data.time - sim_ref) - (time.perf_counter() - wall_ref)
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
