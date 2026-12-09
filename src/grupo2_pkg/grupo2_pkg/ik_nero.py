#!/usr/bin/env python3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty
from grupo2_interfaces.msg import IKState

import mujoco
import os
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

class IK_Nero(Node):
    def __init__(self):
        super().__init__("ik_nero")

        self.joint_names = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"]

        self.joints_state = None
        self.desired_pose = None

        self.last_desired_received = None
        self.heartbeat = False

        self.error_pos_norm = None
        self.error_rot_norm = None
        self.best_error = None        # menor error total visto con el objetivo actual
        self.stalled_cycles = 0       # ciclos seguidos sin mejorar best_error
        self.stalled = False          # True si stalled_cycles superó max_stall_cycles
        self.last_state = None
        self.guard_active = False     # True mientras safe_constraints cancela el movimiento
        self.hold_sent = False        # True si ya se publicó el paso nulo del timeout / not_converged

        self.control_timer = self.create_timer(0.005, self.control_cb)  # 200 Hz, igual que el feedback del brazo

        self.setup_parameters()
        self.init_simulation()
        self.init_communications()

        self.get_logger().info("Nodo IK iniciado")

    def setup_parameters(self):
        # Modelo para la cinematica. Por defecto solo el brazo (misma cinematica que el real).
        # Acepta ruta absoluta o un nombre de archivo, que se busca en NERO_MUJOCO_DIR y en
        # src/mujoco/agilex_arm/agilex_nero subiendo desde este archivo.
        self.declare_parameter("robot_path", "scene_nero_arm.xml")
        self.declare_parameter("alpha", 0.1)
        self.declare_parameter("max_step_joint", 0.016)
        self.declare_parameter("waypoint_timeout", 0.3)      # s sin /ik/desired_pose para detener el brazo (el manager publica a 20 Hz)
        self.declare_parameter("error_pos_th", 0.004)       # m, igual que waypoint_manager
        self.declare_parameter("error_rot_th", 0.02)        # rad
        self.declare_parameter("max_stall_cycles", 400)      # ciclos sin mejorar para declarar not_converged (400 = 2 s a 200 Hz)
        self.declare_parameter("stall_th", 0.01)             # mejora mínima del error normalizado (en tolerancias) para no contar como estancado
        self.declare_parameter("min_singular_value", 0.05)   # por debajo de este sigma_min de la Jacobiana se cancela el movimiento (0.05 ~ codo a 25° de quedar recto)
        self.declare_parameter("joint_limit_margin", 0.05)   # rad antes del límite articular desde donde se cancela un paso que empuja hacia él

        self.robot_scene = resolve_model_path(self.get_parameter("robot_path").value)
        self.alpha = self.get_parameter("alpha").value
        self.max_step_joint = self.get_parameter("max_step_joint").value
        self.waypoint_timeout = self.get_parameter("waypoint_timeout").value
        self.error_pos_th = self.get_parameter("error_pos_th").value
        self.error_rot_th = self.get_parameter("error_rot_th").value
        self.max_stall_cycles = self.get_parameter("max_stall_cycles").value
        self.stall_th = self.get_parameter("stall_th").value
        self.min_singular_value = self.get_parameter("min_singular_value").value
        self.joint_limit_margin = self.get_parameter("joint_limit_margin").value

    def init_simulation(self):
        self.get_logger().info(f"Modelo IK: {self.robot_scene}")
        self.model = mujoco.MjModel.from_xml_path(self.robot_scene)
        self.data = mujoco.MjData(self.model)

        self.jacp = np.zeros((3, self.model.nv))
        self.jacr = np.zeros((3, self.model.nv))

        self.pinch_site_id = self.model.site('pinch_site').id
        self.tip_site_id = self.model.site('tip_site').id

    def init_communications(self):
        self.joint_states_sub = self.create_subscription(JointState, "/feedback/joint_states", self.update_state_cb, 10)
        self.desired_pose_sub = self.create_subscription(PoseStamped, "/ik/desired_pose", self.update_desired_pose_cb, 10)
        self.estop_sub = self.create_subscription(Empty, "/commands/estop", self.estop_cb, 10)

        self.control_joints_pub = self.create_publisher(JointState, "/control/move_j", 10)
        self.ik_state = self.create_publisher(IKState, "/ik/state", 10)

    def update_state_cb(self, msg):
        joints_state = []

        for joint_name in self.joint_names:
            if joint_name not in msg.name:
                self.get_logger().warn(f"MENSAJE DESCARTADO - Falta {joint_name} en /joint_states.")
                return

            index = msg.name.index(joint_name)
            joints_state.append(msg.position[index])

        self.joints_state = np.array(joints_state)

    def update_desired_pose_cb(self, msg):
        pos = msg.pose.position
        ori = msg.pose.orientation

        quat = np.array([ori.x, ori.y, ori.z, ori.w])  # ROS y scipy usan el mismo orden: xyzw

        if np.linalg.norm(quat) < 1e-6:
            self.get_logger().warn("POSE DESCARTADA - Objetivo con cuaternión nulo.")
            return

        rot = Rotation.from_quat(quat)  # normaliza el cuaternión

        new_pose = {"pos": np.array([pos.x, pos.y, pos.z]), "rot": rot.as_matrix(), "quat": rot.as_quat()}

        target_changed = False

        if self.desired_pose is not None:
            pos_changed = not np.allclose(self.desired_pose["pos"], new_pose["pos"], atol=1e-6)
            rot_changed = not np.allclose(self.desired_pose["rot"], new_pose["rot"], atol=1e-6)
            target_changed = pos_changed or rot_changed

        if target_changed or (not self.heartbeat):
            self.reset_progress()

        self.desired_pose = new_pose

        self.last_desired_received = time.monotonic()

        if not self.heartbeat:
            self.get_logger().info(f"POSE RECIBIDA - {self.desired_pose}")
            self.heartbeat = True

    def estop_cb(self, msg):
        # Parada inmediata: se descarta el objetivo (no hay que esperar al timeout) y se sostiene la
        # pose actual. El movimiento solo se reanuda cuando llegue un objetivo nuevo.
        self.get_logger().error("E-STOP - Objetivo descartado, brazo detenido.")

        self.desired_pose = None
        self.last_desired_received = None
        self.heartbeat = False
        self.reset_progress()

        if self.joints_state is not None:
            self.publish_control_joints(np.zeros(7))

    def reset_progress(self):
        self.best_error = None
        self.stalled_cycles = 0
        self.stalled = False
        self.error_pos_norm = None
        self.error_rot_norm = None

    def compute_error(self):
        self.data.qpos[:7] = self.joints_state
        mujoco.mj_forward(self.model, self.data)

        pinch_pos = self.data.site_xpos[self.pinch_site_id]
        pinch_rot = self.data.site_xmat[self.pinch_site_id].reshape(3,3)

        error_pos = self.desired_pose["pos"] - pinch_pos

        R_error = self.desired_pose["rot"] @ pinch_rot.T
        error_rot = Rotation.from_matrix(R_error).as_rotvec()

        self.error_pos_norm = np.linalg.norm(error_pos)
        self.error_rot_norm = np.linalg.norm(error_rot)

        return np.concatenate([error_pos, error_rot])

    def verify_stall(self):
        pos_progress = self.error_pos_norm / self.error_pos_th
        rot_progress = self.error_rot_norm / self.error_rot_th
        total_error = max(pos_progress, rot_progress)

        if (self.best_error is None) or (total_error < self.best_error - self.stall_th):
            self.best_error = total_error
            self.stalled_cycles = 0
        else:
            self.stalled_cycles += 1

        return self.stalled_cycles > self.max_stall_cycles

    def inverse_kinematics(self):
        if (self.joints_state is None) or (self.desired_pose is None):
            return

        error = self.compute_error()
        self.stalled = self.verify_stall()

        mujoco.mj_jacSite(self.model, self.data, self.jacp, self.jacr, self.pinch_site_id)
        jac = np.vstack([self.jacp, self.jacr])[:, :7]

        jac_inv = np.linalg.pinv(jac)
        delta_q = jac_inv @ error
        step = delta_q * self.alpha

        step_norm = np.linalg.norm(step)
        if step_norm > self.max_step_joint:
            step = step * (self.max_step_joint / step_norm)

        if not self.safe_constraints(jac, step):
            return np.zeros(7)

        return step

    def safe_constraints(self, jac, step):
        reason = None

        # Guarda 1: singularidad (valor singular más pequeño de la Jacobiana).
        # Solo cancela si el paso NO aleja al brazo de la singularidad: si tras el paso sigma_min
        # aumenta, se deja pasar para poder salir de ahí.
        sigma_min = np.linalg.svd(jac, compute_uv=False).min()
        if sigma_min < self.min_singular_value:
            sigma_min_next = self.get_sigma_min(self.joints_state + step)

            if sigma_min_next <= sigma_min:
                reason = f"cerca de singularidad (sigma_min={sigma_min:.4f} < {self.min_singular_value}, el paso no la aleja)"

        # Guarda 2: límites articulares. Se mira dónde quedaría la articulación tras el paso (q + step):
        # si quedaría a menos de joint_limit_margin del límite Y el paso empuja hacia él, se cancela.
        # Si el paso aleja la articulación del límite, se deja pasar para poder salir de ahí.
        if reason is None:
            for i in range(7):
                lower = self.model.jnt_range[i, 0]
                upper = self.model.jnt_range[i, 1]
                q = self.joints_state[i]
                q_next = q + step[i]

                if (q_next < lower + self.joint_limit_margin) and (step[i] < 0):
                    reason = f"{self.joint_names[i]} llegaría al límite inferior (q={q:.3f}, q_siguiente={q_next:.3f}, límite={lower:.3f})"
                    break
                if (q_next > upper - self.joint_limit_margin) and (step[i] > 0):
                    reason = f"{self.joint_names[i]} llegaría al límite superior (q={q:.3f}, q_siguiente={q_next:.3f}, límite={upper:.3f})"
                    break

        is_safe = reason is None

        if (not is_safe) and (not self.guard_active):
            self.get_logger().warn(f"SAFE CONSTRAINT - {reason}. Movimiento cancelado.")
        if is_safe and self.guard_active:
            self.get_logger().info("SAFE CONSTRAINT - Condición segura de nuevo, movimiento reanudado.")

        self.guard_active = not is_safe

        return is_safe

    def get_sigma_min(self, q):
        # Valor singular más pequeño de la Jacobiana en la pose q.
        # Sobrescribe self.data: es seguro porque compute_error lo recalcula en cada ciclo.
        self.data.qpos[:7] = q
        mujoco.mj_forward(self.model, self.data)
        mujoco.mj_jacSite(self.model, self.data, self.jacp, self.jacr, self.pinch_site_id)

        jac = np.vstack([self.jacp, self.jacr])[:, :7]

        return np.linalg.svd(jac, compute_uv=False).min()

    def publish_control_joints(self, step):
        target_q = self.joints_state + step

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = target_q.tolist()

        self.control_joints_pub.publish(msg)

    def get_ik_state(self):
        if (self.last_desired_received is None) or (self.joints_state is None) or (self.error_pos_norm is None):
            return IKState.STATE_WAITING

        if not self.heartbeat:
            return IKState.STATE_TIMEOUT

        if (self.error_pos_norm < self.error_pos_th) and (self.error_rot_norm < self.error_rot_th):
            return IKState.STATE_REACHED

        if self.stalled:
            return IKState.STATE_NOT_CONVERGED

        return IKState.STATE_MOVING

    def publish_ik_state(self, state):
        if state != self.last_state:
            self.get_logger().info(f"ESTADO IK - {state}")
            self.last_state = state

        msg = IKState()
        msg.state = state
        msg.error_pos = float("nan") if self.error_pos_norm is None else float(self.error_pos_norm)
        msg.error_rot = float("nan") if self.error_rot_norm is None else float(self.error_rot_norm)

        if self.desired_pose is not None:
            pos = self.desired_pose["pos"]
            quat = self.desired_pose["quat"]

            msg.target.position.x = float(pos[0])
            msg.target.position.y = float(pos[1])
            msg.target.position.z = float(pos[2])
            msg.target.orientation.x = float(quat[0])
            msg.target.orientation.y = float(quat[1])
            msg.target.orientation.z = float(quat[2])
            msg.target.orientation.w = float(quat[3])

        self.ik_state.publish(msg)

    def check_waypoint_timeout(self):
        # True si dejaron de llegar objetivos.
        if self.last_desired_received is None:
            return False

        time_since_last_command = time.monotonic() - self.last_desired_received

        if time_since_last_command <= self.waypoint_timeout:
            return False

        if self.heartbeat:
            self.get_logger().warn(f"HEARTBEAT TIMEOUT - Brazo sin objetivo hace {time_since_last_command:.2f} s.")
            self.get_logger().warn("Deteniendo brazo...")
            self.heartbeat = False

        return True

    def control_cb(self):
        state = self.get_ik_state()
        self.publish_ik_state(state)

        timed_out = self.check_waypoint_timeout()

        # Con timeout o not_converged (un fallo, hasta que llegue un objetivo distinto) no se avanza,
        # pero se publica UNA vez un paso nulo (objetivo = pose actual): si no se publicara nada, el
        # brazo seguiría hacia el último objetivo enviado, que está hasta max_step_joint por delante.
        # Una sola vez, y no en cada ciclo, para no pisar a otro nodo que comande /control/move_j
        # (p. ej. la vuelta a la pose inicial del waypoint_manager).
        if timed_out or (state == IKState.STATE_NOT_CONVERGED):
            if (not self.hold_sent) and (self.joints_state is not None):
                self.publish_control_joints(np.zeros(7))
                self.hold_sent = True
            return

        self.hold_sent = False

        step = self.inverse_kinematics()

        if step is None:
            return

        self.publish_control_joints(step)


MODEL_SUBDIR = os.path.join("mujoco", "agilex_arm", "agilex_nero")


def resolve_model_path(path):
    """Ruta absoluta al modelo MuJoCo: tal cual si existe, si no se busca por nombre."""
    if os.path.isfile(os.path.expanduser(path)):
        return os.path.abspath(os.path.expanduser(path))
    folders = []
    if os.environ.get("NERO_MUJOCO_DIR"):
        folders.append(os.path.expanduser(os.environ["NERO_MUJOCO_DIR"]))
    for parent in Path(__file__).resolve().parents:   # symlink-install: apunta a src/
        folders.append(str(parent / MODEL_SUBDIR))
        folders.append(str(parent / "src" / MODEL_SUBDIR))
    for folder in folders:
        candidate = os.path.join(folder, os.path.basename(path))
        if os.path.isfile(candidate):
            return candidate
    raise FileNotFoundError(f"No se encontro el modelo '{path}'. Define NERO_MUJOCO_DIR o pasa "
                            f"-p robot_path:=/ruta/absoluta.xml. Carpetas probadas: {folders[:4]}...")


def main(args=None):
    rclpy.init(args=args)
    ik_node = IK_Nero()
    try:
        rclpy.spin(ik_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C: salida limpia, sin traceback
    finally:
        ik_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
