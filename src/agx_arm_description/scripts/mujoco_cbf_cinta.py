#!/usr/bin/env python3
"""Cinta con flujo continuo de cubos para probar la CBF de ik_nero_cbf.

Usa scene_nero_cbf_cinta.xml (cinta centrada en (-0.34, 0) y seis cubos libres
de 5 cm) y el puente MujocoBridge, pero en vez de cargar un cubo por orden de
una rutina:

  - arranca con el brazo ya en la pose de espera sobre la cinta (IK al iniciar),
    para que pueda esquivar desde el primer cubo,

  - pone un cubo en la entrada de la cinta cada --periodo segundos,
  - lo empuja con la misma banda idealizada que mujoco_piramide_cinta.py,
  - lo retira (vuelve a su lugar de reposo) cuando llega al final o se cae,
  - publica a 50 Hz (std_msgs/Float64MultiArray) [x, y, z, vx, vy, vz] REALES
    de cada cubo sobre la cinta, en base_link:
      --obstaculos real    en /cbf/obstaculos (la CBF usa el estado exacto)
      --obstaculos sensor  en /cbf/obstaculos_reales (solo para comparar); la CBF
                           usa lo que estima estimador_cubos_sensor desde /proximity
  - dibuja en el visor la colina de la CBF de cada cubo que está usando la CBF
    (en modo sensor, la estimada).

Hardware in the loop (--hil): el sensor URM37 real (proximity_sensor_node) publica
/proximity y el simulado pasa a /proximity_sim. No se cargan cubos automáticos:
los cubos simulados se colocan donde estimador_cubos_sensor dice que están los
cubos reales (/cbf/obstaculos), para verlos en el visor junto al brazo simulado.
Requiere que MuJoCo vaya a tiempo real: si no, el brazo simulado reacciona más
lento que los cubos reales (se avisa en el log).

Sensor /proximity: el del puente (sim_proximity.py) a --sensor-hz (20 Hz, como el
Arduino), con un solo rayo central como en mujoco_piramide_cinta.py: con el cono
de 15 grados el eco de las paredes de la cinta taparía los cubos.
"""
import argparse
import math
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray

from mujoco_viewer import MujocoBridge

# El centro de la cinta (x, y) se lee del body "base_cinta" de la escena. Las
# posiciones a lo largo de la cinta (Y) son relativas a ese centro; mismas
# distancias que mujoco_piramide_cinta.py (cinta de 0.797 m, banda plana +-0.372).
CINTA_Z = 0.064
CUBO = 0.05
DY_ENTRADA = -0.30        # donde aparece cada cubo
DY_INICIO_BANDA = -0.372
DY_FIN = 0.347            # limite del centro del cubo en la banda plana
Z_SOBRE_BANDA = CINTA_Z + CUBO / 2
# Pose inicial del pinch_site: la de espera de esquivar_cubos_cinta, sobre el
# centro de la cinta (justo delante del brazo).
Z_INICIAL = 0.13
# Pinza hacia abajo con Q_ARRIBA de armar_piramide.py (x, y, z, w). Con la cinta
# delante del brazo, la orientación de la recogida en cinta (0, .707, 0, .707)
# deja joint6 en su límite; esta queda a >= 0.2 rad de los límites al subir.
Q_PINZA_ABAJO = (0.5, 0.5, -0.5, 0.5)
Q_SEMILLA = np.array([0.0, 0.40, 0.0, 1.795, 0.0, 0.0, 0.944])  # solución para (-0.34, 0, 0.13)


class CintaCBFBridge(MujocoBridge):
    def __init__(self, scene, velocidad, periodo, joint_speed, altura, sigma, modo_obstaculos, hil=False):
        super().__init__(scene, 'control/joint_states', 'feedback/joint_states',
                         200.0, joint_speed=joint_speed, gravcomp=False)
        cinta = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'base_cinta')
        if cinta < 0:
            raise RuntimeError('Falta el body base_cinta en la escena')
        self.cinta_x = float(self.model.body_pos[cinta][0])
        self.cinta_y = float(self.model.body_pos[cinta][1])
        self.y_entrada = self.cinta_y + DY_ENTRADA
        self.y_inicio = self.cinta_y + DY_INICIO_BANDA
        self.y_fin = self.cinta_y + DY_FIN
        self.velocidad = velocidad
        self.periodo = periodo
        self.altura = altura
        self.sigma = sigma
        self.cubos = []
        for n in range(1, 7):
            b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f'piramide_cubo_{n}')
            j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f'piramide_free_{n}')
            if min(b, j) < 0:
                raise RuntimeError(f'Falta cubo {n} en la escena')
            a, v = int(self.model.jnt_qposadr[j]), int(self.model.jnt_dofadr[j])
            reposo = self.data.qpos[a:a + 7].copy()
            self.cubos.append({'body': b, 'qadr': a, 'dadr': v, 'reposo': reposo, 'en_cinta': False})
        self.pinch = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, 'pinch_site')
        self.pose_inicial()
        self.t_ultima_carga = -math.inf
        self.obstaculos = []           # estado real: [(centro, velocidad)]
        self.obstaculos_cbf = []       # los que usa la CBF (para el visor)
        self.t_obstaculos_cbf = None   # time.monotonic() de la última recepción
        self.hil = hil
        if hil and modo_obstaculos != 'sensor':
            raise ValueError('--hil requiere --obstaculos sensor')
        if self.proximity.pub is None:
            raise RuntimeError('Falta proximity_site en la escena')
        self.proximity.dirs_local = np.array([[0., 0., 1.]])
        self.modo_obstaculos = modo_obstaculos
        topico = '/cbf/obstaculos' if modo_obstaculos == 'real' else '/cbf/obstaculos_reales'
        # En HIL no hay estado real que publicar: los cubos simulados son la estimación.
        self.pub_obs = None if hil else self.create_publisher(Float64MultiArray, topico, 10)
        if modo_obstaculos == 'sensor':
            self.create_subscription(Float64MultiArray, '/cbf/obstaculos', self.obstaculos_cbf_cb, 10)
        self.create_timer(0.02, self.publicar_obstaculos)
        if hil:
            self.get_logger().info(
                f'Cinta CBF (HIL): centro en ({self.cinta_x:.3f}, {self.cinta_y:.3f}) m. Sin cubos automaticos: '
                f'los cubos simulados siguen a los reales que estima /cbf/obstaculos. Sensor simulado en /proximity_sim.')
        else:
            self.get_logger().info(
                f'Cinta CBF: centro en ({self.cinta_x:.3f}, {self.cinta_y:.3f}) m, {self.velocidad:.3f} m/s, un cubo '
                f'cada {self.periodo:.1f} s. Obstaculos {modo_obstaculos}: estado real en {topico}.')

    # ------------------------------------------------------- pose inicial
    def pose_inicial(self):
        """Pone el brazo (qpos y ctrl) con el pinch en la pose de espera sobre la cinta."""
        objetivo = np.array([self.cinta_x, self.cinta_y, Z_INICIAL])
        qx, qy, qz, qw = Q_PINZA_ABAJO
        R_obj = np.zeros(9)
        mujoco.mju_quat2Mat(R_obj, np.array([qw, qx, qy, qz]))
        R_obj = R_obj.reshape(3, 3)
        d = mujoco.MjData(self.model)
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        q = Q_SEMILLA.copy()
        for _ in range(500):
            d.qpos[self._arm_qadr] = q
            mujoco.mj_kinematics(self.model, d)
            mujoco.mj_comPos(self.model, d)   # lo necesita mj_jacSite
            R_err = R_obj @ d.site_xmat[self.pinch].reshape(3, 3).T
            rot = np.zeros(3)
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, R_err.flatten())
            mujoco.mju_quat2Vel(rot, quat, 1.0)
            e = np.concatenate([objetivo - d.site_xpos[self.pinch], rot])
            if np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
                break
            mujoco.mj_jacSite(self.model, d, jacp, jacr, self.pinch)
            dofs = [int(self.model.jnt_dofadr[self.model.actuator_trnid[a, 0]]) for a in self._arm_aid]
            J = np.vstack([jacp, jacr])[:, dofs]
            q = np.clip(q + 0.5 * np.linalg.pinv(J) @ e, self._q_lo, self._q_hi)
        else:
            raise RuntimeError(f'IK de la pose inicial no converge (error {np.linalg.norm(e[:3])*1000:.1f} mm)')
        with self._data_lock:
            self.data.qpos[self._arm_qadr] = q
            self.data.qvel[:] = 0
            self.data.ctrl[self._arm_aid] = q
            self._traj = None
            self._jgoal = None
            mujoco.mj_forward(self.model, self.data)
        self.get_logger().info(f'Brazo en la pose inicial sobre la cinta: pinch={objetivo.round(3).tolist()}, '
                               f'q={np.round(q, 3).tolist()}')

    # ------------------------------------------------------------- cubos
    def _sobre_banda(self, p):
        return (abs(p[0] - self.cinta_x) < 0.05 and self.y_inicio < p[1] < self.y_fin
                and abs(p[2] - Z_SOBRE_BANDA) < 0.009)

    def _retirar(self, cubo):
        a, v = cubo['qadr'], cubo['dadr']
        self.data.qpos[a:a + 7] = cubo['reposo']
        self.data.qvel[v:v + 6] = 0
        cubo['en_cinta'] = False

    def _cargar(self):
        libres = [c for c in self.cubos if not c['en_cinta']]
        if not libres:
            return
        entrada = np.array([self.cinta_x, self.y_entrada, Z_SOBRE_BANDA + 0.0005])
        if any(c['en_cinta'] and np.linalg.norm(self.data.xpos[c['body']] - entrada) < 0.09
               for c in self.cubos):
            return  # entrada ocupada: se intenta en el siguiente paso
        if np.linalg.norm(self.data.site_xpos[self.pinch] - entrada) < 0.13:
            return  # la pinza está en la entrada
        cubo = libres[0]
        a, v = cubo['qadr'], cubo['dadr']
        self.data.qpos[a:a + 3] = entrada
        self.data.qpos[a + 3:a + 7] = [1, 0, 0, 0]
        self.data.qvel[v:v + 6] = 0
        self.data.qvel[v + 1] = self.velocidad
        mujoco.mj_forward(self.model, self.data)  # actualiza xpos antes de revisar los cubos
        cubo['en_cinta'] = True
        self.t_ultima_carga = self.data.time

    def _espejo_hil(self):
        """HIL: coloca un cubo simulado en cada cubo real estimado (cinemático, sin física de cinta)."""
        edad = 0.0 if self.t_obstaculos_cbf is None else min(time.monotonic() - self.t_obstaculos_cbf, 0.1)
        pistas = [(c + v * edad, v) for c, v in self.obstaculos_cbf]
        if self.t_obstaculos_cbf is None or time.monotonic() - self.t_obstaculos_cbf > 0.5:
            pistas = []   # estimador caído: no se inventan cubos
        usados = set()
        for c, v in pistas:
            candidatos = [k for k, cubo in enumerate(self.cubos)
                          if cubo['en_cinta'] and k not in usados
                          and abs(self.data.xpos[cubo['body']][1] - c[1]) < 0.08]
            if candidatos:
                k = min(candidatos, key=lambda k: abs(self.data.xpos[self.cubos[k]['body']][1] - c[1]))
            else:
                libres = [k for k, cubo in enumerate(self.cubos) if not cubo['en_cinta'] and k not in usados]
                if not libres:
                    continue
                k = libres[0]
                self.cubos[k]['en_cinta'] = True
            usados.add(k)
            cubo = self.cubos[k]
            a, dv = cubo['qadr'], cubo['dadr']
            self.data.qpos[a:a + 3] = (c[0], c[1], Z_SOBRE_BANDA)
            self.data.qpos[a + 3:a + 7] = [1, 0, 0, 0]
            self.data.qvel[dv:dv + 6] = 0
            self.data.qvel[dv:dv + 3] = v
            self.data.xfrc_applied[cubo['body']][:] = 0
        for k, cubo in enumerate(self.cubos):
            if cubo['en_cinta'] and k not in usados:
                self._retirar(cubo)
        self.obstaculos = pistas

    def _actualizar_cubos(self):
        if self.hil:
            self._espejo_hil()
            return
        if self.data.time - self.t_ultima_carga >= self.periodo:
            self._cargar()
        obs = []
        for c in self.cubos:
            if not c['en_cinta']:
                continue
            b, v = c['body'], c['dadr']
            p = self.data.xpos[b]
            f = self.data.xfrc_applied[b]
            f[:] = 0
            if p[1] >= self.y_fin or p[2] < CINTA_Z - 0.01:
                self._retirar(c)       # llegó al final o se cayó (p. ej. lo golpeó el brazo)
                continue
            if self._sobre_banda(p):
                vel = self.data.qvel[v:v + 3]
                f[0] = np.clip(-2.0 * vel[0], -0.035, 0.035)
                f[1] = np.clip(2.0 * (self.velocidad - vel[1]), -0.035, 0.035)
            obs.append((p.copy(), self.data.qvel[v:v + 3].copy()))
        self.obstaculos = obs

    def obstaculos_cbf_cb(self, msg):
        d = list(msg.data)
        obs = [(np.array(d[i:i + 3]), np.array(d[i + 3:i + 6])) for i in range(0, len(d) - len(d) % 6, 6)]
        with self._data_lock:
            self.obstaculos_cbf = obs
            self.t_obstaculos_cbf = time.monotonic()

    def publicar_obstaculos(self):
        if self.pub_obs is None:
            return
        with self._data_lock:
            obs = list(self.obstaculos)
        msg = Float64MultiArray()
        msg.data = [float(x) for c, vel in obs for x in (*c, *vel)]
        self.pub_obs.publish(msg)

    def step(self):
        with self._data_lock:
            self._advance_trajectory()
            self._actualizar_cubos()
            mujoco.mj_step(self.model, self.data)

    # ------------------------------------------------------------- visor
    def dibujar_colinas(self, viewer):
        """Elipsoide translúcido por cubo: aproxima la colina h = 0 de la CBF."""
        scn = viewer.user_scn
        scn.ngeom = 0
        obstaculos = self.obstaculos if self.modo_obstaculos == 'real' else self.obstaculos_cbf
        for c, _ in obstaculos:
            if scn.ngeom >= scn.maxgeom:
                break
            mujoco.mjv_initGeom(
                scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_ELLIPSOID,
                np.array([1.5 * self.sigma, 1.5 * self.sigma, self.altura]),
                np.asarray(c, float), np.eye(3).flatten(),
                np.array([1.0, 0.1, 0.1, 0.25], dtype=np.float32))
            scn.ngeom += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scene')
    parser.add_argument('--cube-speed', type=float, default=0.06, help='m/s de la cinta')
    parser.add_argument('--periodo', type=float, default=6.0, help='s entre cubos')
    parser.add_argument('--joint-speed', type=float, default=1.2, help='rad/s del seguidor articular')
    parser.add_argument('--cbf-altura', type=float, default=0.075, help='solo para dibujar la colina')
    parser.add_argument('--cbf-sigma', type=float, default=0.06, help='solo para dibujar la colina')
    parser.add_argument('--obstaculos', choices=('real', 'sensor'), default='real',
                        help='de donde saca la CBF los cubos: estado exacto o sensor /proximity')
    parser.add_argument('--sensor-hz', type=float, default=20.0, help='Hz del sensor /proximity')
    parser.add_argument('--hil', choices=('true', 'false'), default='false',
                        help='true: sensor real en /proximity, el simulado en /proximity_sim y cubos espejo')
    args, _ = parser.parse_known_args()
    if not 0.015 <= args.cube_speed <= 0.15:
        parser.error('cube-speed debe estar entre 0.015 y 0.15 m/s')
    if args.periodo < 1.5:
        parser.error('periodo debe ser >= 1.5 s (los cubos no caben en la entrada)')
    if args.sensor_hz <= 0:
        parser.error('sensor-hz debe ser > 0')
    hil = args.hil == 'true'
    ros_args = ['--ros-args', '-p', f'proximity.rate:={float(args.sensor_hz)}']
    if hil:
        ros_args += ['-p', 'proximity.topic:=proximity_sim']
    rclpy.init(args=ros_args)
    bridge = CintaCBFBridge(args.scene, args.cube_speed, args.periodo, args.joint_speed,
                            args.cbf_altura, args.cbf_sigma, args.obstaculos, hil)
    spin = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
    spin.start()
    try:
        with mujoco.viewer.launch_passive(bridge.model, bridge.data) as viewer:
            sim_ref = bridge.data.time
            wall_ref = last_sync = time.perf_counter()
            rtf_sim, rtf_wall = bridge.data.time, wall_ref
            while viewer.is_running() and rclpy.ok():
                bridge.step()
                now = time.perf_counter()
                if now - rtf_wall >= 5.0:
                    rtf = (bridge.data.time - rtf_sim) / (now - rtf_wall)
                    if hil and rtf < 0.9:
                        bridge.get_logger().warn(
                            f'MuJoCo va a {rtf:.2f}x del tiempo real: en HIL el brazo simulado '
                            f'reacciona mas lento que los cubos reales.')
                    rtf_sim, rtf_wall = bridge.data.time, now
                if now - last_sync >= 1.0 / 60.0:
                    with bridge._data_lock:
                        bridge.dibujar_colinas(viewer)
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
