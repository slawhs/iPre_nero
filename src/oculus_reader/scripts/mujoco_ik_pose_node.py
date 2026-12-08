#!/usr/bin/env python3
"""Reemplazo de arm_ik_pose_node.py para simulación: misma interfaz, IK con MuJoCo.

No necesita Pinocchio, CasADi ni conda: solo mujoco, numpy y scipy, que ya usa el
simulador. Los tópicos son los mismos que el arm_ik_pose_node original, así que
pub_pose.py y pub_delta_pose.py de QuestArmTeleop se usan sin cambios:

  escucha  /delta_pose             PoseStamped  pose objetivo del TCP (marco base)
  escucha  /feedback/joint_states  JointState   estado del brazo (puente MuJoCo)
  publica  /control/joint_states   JointState   joint1..7 (comando directo al puente)
  publica  /control/move_j         JointState   solo al arrancar: lleva el brazo a la
                                                pose inicial de teleop (joint2=-30°, joint4=120°)
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from mujoco_ik import ARM_JOINTS, MujocoArmIK


class MujocoIKPoseNode(Node):
    def __init__(self):
        super().__init__("arm_ik_pose_node")

        self.declare_parameter("model_path", "")
        self.declare_parameter("ee_body", "link7")
        self.declare_parameter("base_body", "base_link")
        self.declare_parameter("tool_translation_xyz", [0.1755, 0.0, -0.0235])
        self.declare_parameter("tool_pre_rot_rpy", [0.0, 0.0, 0.0])
        self.declare_parameter("initial_q", [0.0, -0.5236, 0.0, 2.0944, 0.0, 0.0, 0.0])
        self.declare_parameter("go_to_initial_pose", True)
        self.declare_parameter("w_pos", 1.0)
        self.declare_parameter("w_ori", 0.5)
        self.declare_parameter("damping", 0.05)
        self.declare_parameter("max_iter", 30)
        self.declare_parameter("w_rest", 0.02)
        # límite de velocidad articular del comando (rad/s): evita saltos bruscos
        self.declare_parameter("max_joint_speed", 2.0)
        self.declare_parameter("warn_pos_error", 0.01)
        # Zonas prohibidas (CBF), en el marco base_link. Listas planas:
        #   zone_spheres: [cx, cy, cz, radio,  cx, cy, cz, radio, ...]
        #   zone_boxes:   [cx, cy, cz, hx, hy, hz,  ...]  (semi-lados, ejes de base_link)
        self.declare_parameter("zone_spheres", [0.0])
        self.declare_parameter("zone_boxes", [0.0])
        self.declare_parameter("cbf_margin", 0.03)
        self.declare_parameter("cbf_gamma", 0.5)
        self.declare_parameter("pose_stamped_topic", "/delta_pose")
        self.declare_parameter("feedback_joint_topic", "/feedback/joint_states")
        self.declare_parameter("pin_joint_status_topic", "/control/joint_states")
        self.declare_parameter("move_j_topic", "/control/move_j")

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        model_path = gp("model_path")
        if not model_path:
            raise RuntimeError("Falta el parámetro model_path (escena MuJoCo .xml).")

        self.q_init = np.array(gp("initial_q"), dtype=float)
        zones = []
        sp = list(gp("zone_spheres"))
        for i in range(0, len(sp) - len(sp) % 4, 4):
            zones.append({"type": "sphere", "center": sp[i:i + 3], "radius": sp[i + 3]})
        bx = list(gp("zone_boxes"))
        for i in range(0, len(bx) - len(bx) % 6, 6):
            zones.append({"type": "box", "center": bx[i:i + 3], "half": bx[i + 3:i + 6]})
        self.ik = MujocoArmIK(
            model_path,
            ee_body=gp("ee_body"),
            base_body=gp("base_body"),
            tool_translation_xyz=gp("tool_translation_xyz"),
            tool_pre_rot_rpy=gp("tool_pre_rot_rpy"),
            w_pos=float(gp("w_pos")),
            w_ori=float(gp("w_ori")),
            damping=float(gp("damping")),
            max_iter=int(gp("max_iter")),
            w_rest=float(gp("w_rest")),
            q_rest=self.q_init,
            zones=zones,
            cbf_margin=float(gp("cbf_margin")),
            cbf_gamma=float(gp("cbf_gamma")),
        )
        self.get_logger().info(f"CBF: {len(zones)} zona(s) prohibida(s), margen {gp('cbf_margin')} m")
        self.max_speed = float(gp("max_joint_speed"))
        self.warn_err = float(gp("warn_pos_error"))

        self.q_fb = None        # último feedback
        self.q_cmd = None       # último comando publicado (semilla de la IK)
        self.t_cmd = None
        self.init_done = not gp("go_to_initial_pose")
        self.last_warn = 0.0

        self.pub_cmd = self.create_publisher(JointState, gp("pin_joint_status_topic"), 10)
        self.pub_move_j = self.create_publisher(JointState, gp("move_j_topic"), 10)
        self.create_subscription(JointState, gp("feedback_joint_topic"), self.feedback_cb, 10)
        self.create_subscription(PoseStamped, gp("pose_stamped_topic"), self.pose_cb, 10)
        self.create_timer(0.5, self.initial_pose_timer)

        self.get_logger().info(
            f"IK MuJoCo lista. Modelo={model_path}, entrada={gp('pose_stamped_topic')}, "
            f"salida={gp('pin_joint_status_topic')}")

    # ------------------------------------------------------------------ feedback
    def feedback_cb(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            self.q_fb = np.array([pos[j] for j in ARM_JOINTS])

    def initial_pose_timer(self):
        """Lleva el brazo a la pose inicial (con move_j, que el puente interpola)."""
        if self.init_done or self.q_fb is None:
            return
        if np.max(np.abs(self.q_fb - self.q_init)) < 0.02:
            self.init_done = True
            self.get_logger().info("Brazo en la pose inicial: listo para teleoperar (A = empezar).")
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINTS)
        msg.position = self.q_init.tolist()
        self.pub_move_j.publish(msg)

    # ------------------------------------------------------------------ IK
    def pose_cb(self, msg: PoseStamped):
        if self.q_fb is None:
            self.get_logger().warn("Sin /feedback/joint_states todavía.", throttle_duration_sec=2.0)
            return
        if not self.init_done:
            self.get_logger().warn("El brazo aún va a la pose inicial.", throttle_duration_sec=2.0)
            return

        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        o = msg.pose.orientation
        R = Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix()

        now = self.get_clock().now().nanoseconds * 1e-9
        # si no hubo comandos recientes (teleop detenida), parte desde el feedback real
        if self.q_cmd is None or self.t_cmd is None or now - self.t_cmd > 0.5:
            seed = self.q_fb.copy()
            dt = 1.0 / 30.0
        else:
            seed = self.q_cmd
            dt = max(now - self.t_cmd, 1e-3)

        q, err_p, err_o = self.ik.solve(p, R, seed)
        if not np.all(np.isfinite(q)):
            self.get_logger().error("IK devolvió valores no finitos; se descarta.")
            return

        # límite de velocidad respecto al último comando
        step = q - seed
        max_step = self.max_speed * dt
        if np.max(np.abs(step)) > max_step:
            q = seed + step * (max_step / np.max(np.abs(step)))

        if err_p > self.warn_err and now - self.last_warn > 1.0:
            self.last_warn = now
            self.get_logger().warn(
                f"Objetivo fuera de alcance: error {err_p * 100:.1f} cm / {np.degrees(err_o):.1f}°")

        out = JointState()
        out.header.stamp = msg.header.stamp
        out.name = list(ARM_JOINTS)
        out.position = q.tolist()
        self.pub_cmd.publish(out)
        self.q_cmd, self.t_cmd = q, now


def main(args=None):
    rclpy.init(args=args)
    node = MujocoIKPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
