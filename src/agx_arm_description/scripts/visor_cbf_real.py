#!/usr/bin/env python3
"""Gemelo digital del brazo real para la CBF: solo visualiza, no simula ni publica.

  escucha  /feedback/joint_states  sensor_msgs/JointState      brazo real (driver agx_arm_ctrl)
  escucha  /cbf/obstaculos         std_msgs/Float64MultiArray  cubos que usa la CBF

Carga scene_nero_cbf_cinta.xml, pone el brazo en las articulaciones medidas y
los cubos donde los ve la CBF, y dibuja la colina de cada cubo. No hace
mj_step ni publica /feedback/joint_states: puede correr junto al driver real.
"""
import argparse
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM_JOINTS = [f'joint{i}' for i in range(1, 8)]
CUBO = 0.05


class VisorCBFReal(Node):
    def __init__(self, scene, altura, sigma):
        super().__init__('visor_cbf_real')
        self.model = mujoco.MjModel.from_xml_path(scene)
        self.data = mujoco.MjData(self.model)
        self.lock = threading.Lock()
        self.altura, self.sigma = altura, sigma
        self.qadr = [int(self.model.jnt_qposadr[self.model.joint(j).id]) for j in ARM_JOINTS]
        self.cubos = []
        for n in range(1, 7):
            j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f'piramide_free_{n}')
            if j >= 0:
                a = int(self.model.jnt_qposadr[j])
                self.cubos.append((a, self.data.qpos[a:a + 7].copy()))
        self.obstaculos = []
        self.t_feedback = None
        self.create_subscription(JointState, '/feedback/joint_states', self.joints_cb, 10)
        self.create_subscription(Float64MultiArray, '/cbf/obstaculos', self.obstaculos_cb, 10)
        self.get_logger().info(f'Gemelo digital: {scene}. Solo visualiza.')

    def joints_cb(self, msg):
        if not all(j in msg.name for j in ARM_JOINTS):
            return
        with self.lock:
            for j, a in zip(ARM_JOINTS, self.qadr):
                self.data.qpos[a] = msg.position[msg.name.index(j)]
            self.t_feedback = time.monotonic()

    def obstaculos_cb(self, msg):
        d = list(msg.data)
        with self.lock:
            self.obstaculos = [np.array(d[i:i + 3]) for i in range(0, len(d) - len(d) % 6, 6)]

    def actualizar(self, viewer):
        with self.lock:
            for k, (a, reposo) in enumerate(self.cubos):
                if k < len(self.obstaculos):
                    self.data.qpos[a:a + 3] = self.obstaculos[k]
                    self.data.qpos[a + 3:a + 7] = [1, 0, 0, 0]
                else:
                    self.data.qpos[a:a + 7] = reposo
            mujoco.mj_kinematics(self.model, self.data)
            scn = viewer.user_scn
            scn.ngeom = 0
            for c in self.obstaculos:
                if scn.ngeom >= scn.maxgeom:
                    break
                mujoco.mjv_initGeom(
                    scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_ELLIPSOID,
                    np.array([1.5 * self.sigma, 1.5 * self.sigma, self.altura]),
                    np.asarray(c, float), np.eye(3).flatten(),
                    np.array([1.0, 0.1, 0.1, 0.25], dtype=np.float32))
                scn.ngeom += 1
            viewer.sync()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scene')
    parser.add_argument('--cbf-altura', type=float, default=0.1)
    parser.add_argument('--cbf-sigma', type=float, default=0.08)
    args, _ = parser.parse_known_args()
    rclpy.init(args=[])
    node = VisorCBFReal(args.scene, args.cbf_altura, args.cbf_sigma)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
            while viewer.is_running() and rclpy.ok():
                node.actualizar(viewer)
                time.sleep(1.0 / 30.0)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin.join(timeout=1.0)
        node.destroy_node()


if __name__ == '__main__':
    main()
