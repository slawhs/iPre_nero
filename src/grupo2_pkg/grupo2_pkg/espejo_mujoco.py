#!/usr/bin/env python3
"""Espejo MuJoCo del montaje real: muestra lo que hace el brazo real, sin simular nada.

  escucha  /feedback/joint_states  sensor_msgs/JointState  brazo real (joint1..7 + 'gripper', ancho en m)
  escucha  /proximity              sensor_msgs/Range       sensor real (modo linea: mira en +y por la cinta)

No hay fisica: cada cuadro se copian las articulaciones del brazo real al modelo y el cubo
se ubica donde lo ve el sensor, con la misma cuenta que recoger_cubo:
    y_cubo = sensor_y + lectura + medio_cubo   (sensor_y de calibrar_agarre si coincide el punto)
Cuando el dedo tapa el eco (y > y_max_medida) el cubo sigue a la ultima velocidad medida.
Si la pinza se cierra al ancho de un cubo con el cubo entre los dedos, el cubo va pegado a la
pinza hasta que se abre; ahi queda donde se solto (asi se ve la piramide) y el siguiente cubo
de la escena pasa a ser el de la cinta.

Lo lanza nero_base.launch.py en mode:=real (espejo:=false para no abrirlo). Sirve igual con
un bag:  ros2 run grupo2_pkg espejo_mujoco --ros-args --params-file .../recoger_cubo_real.yaml
         ros2 bag play <bag>
"""

import os
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState, Range

ARM_JOINTS = [f'joint{i}' for i in range(1, 8)]
N_CUBOS = 6


def escena_por_defecto():
    """scene_nero_piramide_cinta_real.xml del workspace fuente (o NERO_MUJOCO_DIR)."""
    if os.environ.get('NERO_MUJOCO_DIR'):
        return str(Path(os.environ['NERO_MUJOCO_DIR']) / 'scene_nero_piramide_cinta_real.xml')
    for p in [Path(__file__).resolve(), Path.cwd(), Path.home() / 'iPre_nero']:
        for d in [p, *p.parents]:
            f = d / 'src/mujoco/agilex_arm/agilex_nero/scene_nero_piramide_cinta_real.xml'
            if f.is_file():
                return str(f)
    return ''


class EspejoMujoco(Node):
    def __init__(self):
        super().__init__('espejo_mujoco')
        p = {
            'escena': escena_por_defecto(),
            'visor': True,                      # False: sin ventana (pruebas con bags)
            'fps': 60.0,
            # Geometria: mismos nombres y valores que recoger_cubo_real.yaml
            'objetivo_pinch': [-0.34, 0.275, 0.115],
            'y_encuentro': 0.275,
            'sensor_y': -0.344,
            'medio_cubo': 0.025,
            'y_max_medida': 0.215,
            'usar_calibracion': True,
            'archivo_calibracion': '~/.ros/grupo2/calibracion_agarre.yaml',
            'modo_sensor': 'linea',
            'ancho_min': 0.035,
            'ancho_max': 0.065,
            'apertura_cerrada': 0.035,
            'margen_sin_cubo': 0.003,
            'altura_cinta': 0.07,               # m, superficie de la banda
            'y_fin_cinta': 0.42,                # m, el cubo no pasa de aqui
            't_extrapolar': 3.0,                # s siguiendo al cubo sin lecturas
            'v_min': 0.01,                      # m/s
        }
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        self.aplicar_calibracion()

        if not self.escena or not os.path.isfile(self.escena):
            raise RuntimeError(f'No encuentro la escena MuJoCo ({self.escena!r}): usa -p escena:=<ruta>.')
        self.model = mujoco.MjModel.from_xml_path(self.escena)
        self.data = mujoco.MjData(self.model)
        self.lock = threading.Lock()

        def jid(nombre):
            j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, nombre)
            if j < 0:
                raise RuntimeError(f'Falta el joint {nombre} en la escena')
            return int(self.model.jnt_qposadr[j])
        self.q_brazo = {n: jid(n) for n in ARM_JOINTS}
        self.q_dedo1, self.q_dedo2 = jid('gripper_joint1'), jid('gripper_joint2')
        self.cubos = [jid(f'piramide_free_{n}') for n in range(1, N_CUBOS + 1)]
        self.reposo = [self.data.qpos[a:a + 3].copy() for a in self.cubos]
        self.pinch = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, 'pinch_site')
        # El sensor de la escena donde esta el real (sensor_y)
        b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'proximity_sensor')
        if b >= 0:
            self.model.body_pos[b][1] = self.sensor_y
        mujoco.mj_forward(self.model, self.data)

        self.x_cinta = float(self.objetivo_pinch[0])
        self.z_cubo = self.altura_cinta + self.medio_cubo
        self.activo = 0                 # indice del cubo de la cinta
        self.pegado = None              # posicion del cubo en el marco del pinch_site
        self.lecturas = []              # (t, y) recientes del cubo en la cinta
        self.t_ultima = None
        self.ancho = None
        self.t_banda = None             # desde cuando la pinza esta al ancho de un cubo
        self.recibido_brazo = False

        if self.modo_sensor != 'linea':
            self.get_logger().warn(
                f'modo_sensor {self.modo_sensor}: el espejo solo ubica el cubo con el sensor en linea. '
                f'El brazo se ve igual.')
        self.create_subscription(JointState, '/feedback/joint_states', self.js_cb, 10)
        self.create_subscription(Range, '/proximity', self.prox_cb, 10)
        self.create_timer(1.0 / 20.0, self.actualizar_cubo)
        self.get_logger().info(
            f'Espejo MuJoCo: {Path(self.escena).name}, sensor_y = {self.sensor_y:.3f}, '
            f'cinta en x = {self.x_cinta:.3f}, cubo en z = {self.z_cubo:.3f}.')

    def aplicar_calibracion(self):
        """Misma regla que recoger_cubo: sensor_y de la calibracion si es del mismo punto."""
        ruta = os.path.expanduser(self.archivo_calibracion)
        if not self.usar_calibracion or not os.path.exists(ruta):
            return
        with open(ruta) as f:
            cal = yaml.safe_load(f)
        if np.linalg.norm(np.array(cal['objetivo_pinch'], dtype=float) - np.array(self.objetivo_pinch)) > 0.005:
            return
        self.sensor_y = self.y_encuentro - float(cal['rango_agarre']) - self.medio_cubo

    # ---------------- entradas ----------------

    def js_cb(self, msg):
        with self.lock:
            for nombre, q in zip(msg.name, msg.position):
                if nombre in self.q_brazo:
                    self.data.qpos[self.q_brazo[nombre]] = q
                elif nombre == 'gripper':
                    self.ancho = float(q)
                    d = min(max(self.ancho / 2.0, 0.0), 0.05)
                    self.data.qpos[self.q_dedo1] = d
                    self.data.qpos[self.q_dedo2] = -d
            mujoco.mj_kinematics(self.model, self.data)
        if not self.recibido_brazo:
            self.recibido_brazo = True
            self.get_logger().info('Recibiendo el brazo real (/feedback/joint_states).')

    def prox_cb(self, msg):
        if self.modo_sensor != 'linea' or not (msg.min_range < msg.range < msg.max_range):
            return
        y = self.sensor_y + msg.range + self.medio_cubo
        if y > self.y_max_medida:
            return      # el dedo (o nada) tapa el eco: se extrapola
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.lecturas.append((t, y))
        self.lecturas = [(ti, yi) for ti, yi in self.lecturas if t - ti <= 0.5]
        self.t_ultima = time.monotonic()

    # ---------------- cubo ----------------

    def poner_cubo(self, i, pos):
        a = self.cubos[i]
        self.data.qpos[a:a + 3] = pos
        self.data.qpos[a + 3:a + 7] = [1.0, 0.0, 0.0, 0.0]

    def velocidad(self):
        if len(self.lecturas) < 4:
            return 0.0
        t, y = np.array(self.lecturas).T
        if t[-1] - t[0] < 0.1:
            return 0.0
        return float(np.polyfit(t - t[-1], y, 1)[0])

    def actualizar_cubo(self):
        with self.lock:
            pinch = self.data.site_xpos[self.pinch].copy()
            rot = self.data.site_xmat[self.pinch].reshape(3, 3).copy()
            a = self.cubos[self.activo]
            cubo = self.data.qpos[a:a + 3].copy()
            ancho = self.ancho

            if self.pegado is not None:
                if ancho is not None and ancho > self.ancho_max + 0.01:
                    # Se solto: queda donde esta, apoyado (no por debajo del suelo)
                    self.pegado = None
                    cubo[2] = max(cubo[2], self.medio_cubo)
                    self.poner_cubo(self.activo, cubo)
                    self.get_logger().info(
                        f'Cubo {self.activo + 1} soltado en {np.round(cubo, 3).tolist()}.')
                    self.activo = (self.activo + 1) % N_CUBOS
                    self.poner_cubo(self.activo, self.reposo[self.activo])
                    self.lecturas = []
                    self.t_ultima = None
                else:
                    self.poner_cubo(self.activo, pinch + rot @ self.pegado)
                mujoco.mj_kinematics(self.model, self.data)
                return

            # En la cinta: ultima lectura, o extrapolado si el dedo tapa el eco
            en_cinta = False
            if self.t_ultima is not None and self.lecturas:
                desde = time.monotonic() - self.t_ultima
                y = self.lecturas[-1][1]
                if desde < 0.15:
                    en_cinta = True
                else:
                    v = self.velocidad()
                    if v > self.v_min and desde < self.t_extrapolar:
                        y = min(y + v * desde, self.y_fin_cinta)
                        en_cinta = True
                if en_cinta:
                    cubo = np.array([self.x_cinta, y, self.z_cubo])
                    self.poner_cubo(self.activo, cubo)
            if not en_cinta and self.t_ultima is not None:
                # Sin lecturas ni extrapolacion: el cubo ya no esta en la cinta
                self.poner_cubo(self.activo, self.reposo[self.activo])
                self.t_ultima = None
                self.lecturas = []

            # Agarre: pinza quieta 0.2 s al ancho de un cubo con el cubo entre los dedos (un
            # cierre sin cubo pasa por ese ancho sin detenerse)
            if (ancho is not None and self.ancho_min - 0.005 <= ancho <= self.ancho_max
                    and ancho > self.apertura_cerrada + self.margen_sin_cubo
                    and np.linalg.norm(cubo - pinch) < 0.035):
                if self.t_banda is None:
                    self.t_banda = time.monotonic()
            else:
                self.t_banda = None
            if self.t_banda is not None and time.monotonic() - self.t_banda >= 0.2:
                self.t_banda = None
                self.pegado = rot.T @ (cubo - pinch)
                self.get_logger().info(
                    f'Cubo {self.activo + 1} agarrado en y = {cubo[1]:.3f} '
                    f'(pinza en y = {pinch[1]:.3f}, apertura {100 * ancho:.1f} cm).')
            mujoco.mj_kinematics(self.model, self.data)

    # ---------------- visor ----------------

    def correr_visor(self):
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            while viewer.is_running() and rclpy.ok():
                with self.lock:
                    mujoco.mj_forward(self.model, self.data)
                    viewer.sync()
                time.sleep(1.0 / self.fps)


def main(args=None):
    rclpy.init(args=args)
    nodo = EspejoMujoco()
    try:
        if nodo.visor:
            hilo = threading.Thread(target=rclpy.spin, args=(nodo,), daemon=True)
            hilo.start()
            nodo.correr_visor()
        else:
            rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
