#!/usr/bin/env python3
"""Ventana de MuJoCo que refleja el brazo (gemelo digital). No simula física.

  escucha  /feedback/joint_states  JointState  (brazo real) -> mueve el modelo
  escucha  /delta_pose             PoseStamped (opcional)   -> esfera verde = objetivo del Quest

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


class MujocoMirror(Node):
    def __init__(self):
        super().__init__("mujoco_mirror")
        self.declare_parameter("model_path", "")
        self.declare_parameter("joint_topic", "/feedback/joint_states")
        self.declare_parameter("target_topic", "/delta_pose")
        self.declare_parameter("show_target", True)
        self.declare_parameter("base_body", "base_link")
        self.declare_parameter("fps", 60.0)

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

        self.fps = float(gp("fps"))
        self.show_target = bool(gp("show_target"))
        self.target = None
        self.create_subscription(JointState, gp("joint_topic"), self.joint_cb, 10)
        if self.show_target:
            self.create_subscription(PoseStamped, gp("target_topic"), self.target_cb, 10)
        self.get_logger().info(f"Espejo MuJoCo listo: {path} <- {gp('joint_topic')}")

    def joint_cb(self, msg: JointState):
        # solo mueve los joints que existan en el modelo (los demás se ignoran)
        for name, pos in zip(msg.name, msg.position):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid >= 0:
                self.data.qpos[self.model.jnt_qposadr[jid]] = pos

    def target_cb(self, msg: PoseStamped):
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.target = self.base_p + self.base_R @ p
        self.t_target = time.time()

    def run(self):
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            period = 1.0 / max(self.fps, 1.0)
            while viewer.is_running() and rclpy.ok():
                t0 = time.time()
                rclpy.spin_once(self, timeout_sec=0.0)
                mujoco.mj_forward(self.model, self.data)
                if self.show_target:
                    scn = viewer.user_scn
                    scn.ngeom = 0
                    # el objetivo solo se dibuja mientras llega /delta_pose (teleop activa)
                    if self.target is not None and time.time() - self.t_target < 0.5:
                        mujoco.mjv_initGeom(
                            scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.array([0.012, 0.0, 0.0]), self.target,
                            np.eye(3).flatten(), np.array([0.1, 0.9, 0.2, 0.6], dtype=np.float32))
                        scn.ngeom = 1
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
