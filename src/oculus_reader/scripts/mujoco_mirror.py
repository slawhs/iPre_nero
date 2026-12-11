#!/usr/bin/env python3
"""Ventana de MuJoCo que refleja el brazo (gemelo digital). No simula física.

  escucha  /feedback/joint_states  JointState  (brazo real) -> mueve el modelo
  escucha  /delta_pose             PoseStamped (opcional)   -> esfera = objetivo del Quest
                                     verde: teleop activa (llega /delta_pose)
  escucha  /delta_pose_preview     PoseStamped (opcional)   -> naranja: teleop detenida, adónde
                                     iría el objetivo (sigue a la mano; al pulsar A parte del TCP)
  escucha  /ik_pos_error           Float32 (opcional)       -> magenta: objetivo fuera de alcance de la IK

Dibuja también las zonas prohibidas del CBF (zone_spheres / zone_boxes, marco base_link),
en rojo translúcido, y el margen cbf_margin como una capa más tenue.

Usa mujoco.viewer.launch_passive, así que necesita una pantalla (DISPLAY).
Para ver el comando de la IK en vez del estado real:  joint_topic:=/control/joint_states
"""

import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32


class MujocoMirror(Node):
    def __init__(self):
        super().__init__("mujoco_mirror")
        self.declare_parameter("model_path", "")
        self.declare_parameter("joint_topic", "/feedback/joint_states")
        self.declare_parameter("target_topic", "/delta_pose")
        self.declare_parameter("preview_topic", "/delta_pose_preview")
        self.declare_parameter("show_target", True)
        self.declare_parameter("base_body", "base_link")
        self.declare_parameter("fps", 60.0)
        self.declare_parameter("zone_spheres", [0.0])   # [cx, cy, cz, r, ...]
        self.declare_parameter("zone_boxes", [0.0])     # [cx, cy, cz, hx, hy, hz, ...]
        self.declare_parameter("cbf_margin", 0.0)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        path = gp("model_path")
        if not path:
            raise RuntimeError("Falta el parámetro model_path (escena MuJoCo .xml).")
        self.model = mujoco.MjModel.from_xml_path(path)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        b = self.model.body(gp("base_body")).id
        self.base_p = self.data.xpos[b].copy()
        self.base_R = self.data.xmat[b].reshape(3, 3).copy()

        # zonas del CBF en coordenadas de mundo: (tipo geom, tamaño, centro)
        m = float(gp("cbf_margin"))
        self.zones = []
        sp = list(gp("zone_spheres"))
        for i in range(0, len(sp) - len(sp) % 4, 4):
            c = self.base_p + self.base_R @ np.array(sp[i:i + 3])
            self.zones.append((mujoco.mjtGeom.mjGEOM_SPHERE, np.array([sp[i + 3], 0, 0]), np.array([m, 0, 0]), c))
        bx = list(gp("zone_boxes"))
        for i in range(0, len(bx) - len(bx) % 6, 6):
            c = self.base_p + self.base_R @ np.array(bx[i:i + 3])
            self.zones.append((mujoco.mjtGeom.mjGEOM_BOX, np.array(bx[i + 3:i + 6]), np.full(3, m), c))
        self.fps = float(gp("fps"))
        self.show_target = bool(gp("show_target"))
        self.target = None
        self.preview = None
        self.ik_err = 0.0
        self.t_target = 0.0
        self.create_subscription(JointState, gp("joint_topic"), self.joint_cb, 10)
        if self.show_target:
            self.create_subscription(PoseStamped, gp("target_topic"), self.target_cb, 10)
            self.create_subscription(PoseStamped, gp("preview_topic"), self.preview_cb, 10)
            self.create_subscription(Float32, "/ik_pos_error", self.err_cb, 10)
        self.get_logger().info(f"Espejo MuJoCo listo: {path} <- {gp('joint_topic')}")

    def joint_cb(self, msg: JointState):
        # solo mueve los joints que existan en el modelo (los demás se ignoran)
        for name, pos in zip(msg.name, msg.position):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid >= 0:
                self.data.qpos[self.model.jnt_qposadr[jid]] = pos

    def _to_world(self, msg: PoseStamped):
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        return self.base_p + self.base_R @ p

    def target_cb(self, msg: PoseStamped):
        self.target = self._to_world(msg)
        self.t_target = time.time()

    def err_cb(self, msg: Float32):
        self.ik_err = msg.data

    def preview_cb(self, msg: PoseStamped):
        self.preview = self._to_world(msg)

    def run(self):
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            period = 1.0 / max(self.fps, 1.0)
            while viewer.is_running() and rclpy.ok():
                t0 = time.time()
                rclpy.spin_once(self, timeout_sec=0.0)
                mujoco.mj_forward(self.model, self.data)
                scn = viewer.user_scn
                scn.ngeom = 0
                Rb = self.base_R.flatten()
                for gtype, size, marg, c in self.zones:
                    # núcleo (rojo) y núcleo + margen (tenue): lo que el CBF realmente evita
                    for sz, rgba in ((size, [0.9, 0.1, 0.1, 0.35]), (size + marg, [0.9, 0.1, 0.1, 0.12])):
                        if scn.ngeom < scn.maxgeom:
                            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], gtype, sz, c, Rb,
                                                np.array(rgba, dtype=np.float32))
                            scn.ngeom += 1
                if self.show_target:
                    # verde: objetivo de la teleop activa; naranja: vista previa con la teleop detenida
                    active = self.target is not None and time.time() - self.t_target < 0.5
                    pos = self.target if active else self.preview
                    if pos is not None and scn.ngeom < scn.maxgeom:
                        if not active:
                            rgba = [1.0, 0.55, 0.0, 0.6]      # naranja: vista previa
                        elif self.ik_err > 0.02:
                            rgba = [0.9, 0.1, 0.9, 0.7]       # magenta: fuera de alcance
                        else:
                            rgba = [0.1, 0.9, 0.2, 0.6]       # verde: siguiendo
                        mujoco.mjv_initGeom(
                            scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.array([0.012, 0.0, 0.0]), pos,
                            np.eye(3).flatten(), np.array(rgba, dtype=np.float32))
                        scn.ngeom += 1
                viewer.sync()
                time.sleep(max(0.0, period - (time.time() - t0)))


def main(args=None):
    rclpy.init(args=args)
    node = MujocoMirror()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
