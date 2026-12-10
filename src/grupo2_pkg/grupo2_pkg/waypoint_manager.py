#!/usr/bin/env python3

"""Ejecutor de waypoints: recibe comandos sueltos, los encola y los ejecuta en orden.

No hay cinemática ni planificación: el nodo solo traduce cada comando de la cola
a un setpoint y espera a que se confirme que se cumplió antes de pasar al siguiente.
Los movimientos los resuelve ik_nero (pose del pinch_site -> articulaciones).

Tópicos usados (los que levanta `ros2 launch nero_ctrl nero_can_ctrl.launch.py
mode:=sim rviz:=false`):

  publica  /ik/desired_pose       geometry_msgs/PoseStamped  -> pose objetivo del pinch_site (a 20 Hz mientras dure el movimiento)
  publica  /control/move_j        sensor_msgs/JointState     -> vuelta a la pose inicial
  publica  /control/joint_states  sensor_msgs/JointState     -> apertura gripper
  escucha  /ik/state              grupo2_interfaces/IKState  -> si ik_nero llegó, avanza o no converge
  escucha  /feedback/joint_states sensor_msgs/JointState     -> articulaciones y apertura reales

Comandos propios:

  escucha  /commands/waypoints       grupo2_interfaces/Waypoint  -> encolar un comando
  escucha  /commands/cancel_waypoint std_msgs/UInt16             -> cancelar por id (0 = todo)
  escucha  /commands/estop           std_msgs/Empty              -> parada: vacia la cola y clava el brazo
  escucha  /commands/home            std_msgs/Empty              -> vacia la cola y vuelve a la pose inicial
                                                                 (Enter en la terminal de nero_base)
"""

import math
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from grupo2_interfaces.msg import IKState, Waypoint
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, UInt16


# ============================================================
# CONSTANTES DEL CONTROLADOR
# ============================================================

# Comandos admitidos en grupo2_interfaces/Waypoint
COMMAND_MOVE = Waypoint.COMMAND_MOVE
COMMAND_GRIPPER = Waypoint.COMMAND_GRIPPER

# Pose inicial que publica nero_ctrl/can_module.py al arrancar (joint1..7 + gripper).
# El nodo vuelve aquí si un comando falla.
ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]
INIT_POSE = [0.0, -0.40, 0.0, 2.0, 0.0, 0.0, 0.0, 0.05]
INIT_EFFORT = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

# Etapas de la máquina de estados
WAIT_FEEDBACK = "wait_feedback"
IDLE = "idle"
SEND_WAYPOINT = "send_waypoint"
MOVING = "moving"
GRIPPER = "gripper"
GOING_HOME = "going_home"


class WaypointManager(Node):
    def __init__(self):
        super().__init__("waypoint_manager")

        #? --- Atributos ---

        self.waypoints_queue = deque()  # comandos pendientes, se ejecuta siempre el primero
        self.active_waypoint = None     # comando en ejecución (ya salió de la cola)

        self.stage = WAIT_FEEDBACK
        self.t0 = None
        self.stage_timeout = None

        self.ik_state = None            # último IKState recibido de ik_nero
        self.ik_state_time = None       # momento en que llegó
        self.gripper_width = None
        self.joint_positions = None

        self.pos_setpoint = None
        self.gripper_setpoint = None
        self.gripper_sends = None       # envíos de la orden de pinza en curso (None = no hay reenvío pendiente)
        self.gripper_last_send = None   # momento del último envío
        self.gripper_start_width = None # apertura justo antes de la orden, para saber si la pinza se movió
        self.home_sent = False          # True cuando ya se mandó la pose inicial tras abortar

        self.setup_parameters()
        self.init_communications()

        self.get_logger().info("Ejecutor de waypoints listo. Esperando feedback del controlador...")

    def setup_parameters(self):
        # El gripper es exponencial con tau ~2 s: llega exacto, pero tarda ~6 s en
        # entrar en 2 mm y ~12 s en clavarlo. Que un movimiento llegue o no converja
        # lo decide ik_nero (/ik/state), aquí solo se vigila que ik_nero responda.
        self.declare_parameter("gripper_tolerance", 0.002)  # m
        self.declare_parameter("joint_tolerance", 0.02)     # rad
        self.declare_parameter("move_timeout", 15.0)        # s, solo para volver a la pose inicial
        self.declare_parameter("gripper_timeout", 10.0)     # s
        self.declare_parameter("ik_timeout", 1.0)           # s sin respuesta útil de ik_nero para abortar
        # El driver real a veces ignora una orden suelta de pinza: se reenvía cada
        # gripper_retry_period s (como mucho una vez por ciclo) hasta que la pinza se mueve
        # gripper_moved m, y se deja de reenviar pasados gripper_retry_window s.
        self.declare_parameter("gripper_retry_period", 0.04)  # s
        self.declare_parameter("gripper_retry_window", 2.0)   # s
        self.declare_parameter("gripper_moved", 0.005)        # m

        self.gripper_tolerance = self.get_parameter("gripper_tolerance").value
        self.joint_tolerance = self.get_parameter("joint_tolerance").value
        self.move_timeout = self.get_parameter("move_timeout").value
        self.gripper_timeout = self.get_parameter("gripper_timeout").value
        self.ik_timeout = self.get_parameter("ik_timeout").value
        self.gripper_retry_period = self.get_parameter("gripper_retry_period").value
        self.gripper_retry_window = self.get_parameter("gripper_retry_window").value
        self.gripper_moved = self.get_parameter("gripper_moved").value

    def init_communications(self):
        # Publishers
        self.pub_ik_pose = self.create_publisher(PoseStamped, "/ik/desired_pose", 10)
        self.pub_joints = self.create_publisher(JointState, "/control/move_j", 10)
        self.pub_direct = self.create_publisher(JointState, "/control/joint_states", 10)

        # Subscribers
        self.create_subscription(IKState, "/ik/state", self.ik_state_cb, 10)
        self.create_subscription(JointState, "/feedback/joint_states", self.joint_states_cb, 10)
        self.create_subscription(Waypoint, "/commands/waypoints", self.waypoint_cb, 50)
        self.create_subscription(UInt16, "/commands/cancel_waypoint", self.cancel_waypoint_cb, 10)
        self.create_subscription(Empty, "/commands/estop", self.estop_cb, 10)
        self.create_subscription(Empty, "/commands/home", self.home_cb, 10)

        # Timers: 20 Hz, porque en MOVING la pose se repite como latido (ik_nero se detiene si deja de llegar)
        self.timer = self.create_timer(0.05, self.routine_cb)


    # ======= Callbacks feedback =======
    def ik_state_cb(self, msg):     #? Estado de ik_nero: moving / reached / not_converged ...
        self.ik_state = msg
        self.ik_state_time = time.monotonic()

    def joint_states_cb(self, msg):  #? Articulaciones y apertura reales
        if "gripper" in msg.name:
            i = msg.name.index("gripper")
            if i < len(msg.position):
                self.gripper_width = float(msg.position[i])

        positions = []
        for joint in ARM_JOINTS:
            if joint not in msg.name:
                return
            positions.append(float(msg.position[msg.name.index(joint)]))

        self.joint_positions = positions
    # ==================================


    # ======= Callbacks comandos =======
    def waypoint_cb(self, msg):      #? Encolar un comando nuevo
        command = msg.command.strip().lower()

        if command not in (COMMAND_MOVE, COMMAND_GRIPPER):
            self.get_logger().warn(f"Comando desconocido '{msg.command}': descartado. Usa '{COMMAND_MOVE}' o '{COMMAND_GRIPPER}'.")
            return

        # El id tiene que ser único mientras esté pendiente, o cancelar sería ambiguo
        if msg.id != 0 and self.find_waypoint(msg.id) is not None:
            self.get_logger().warn(f"El id {msg.id} ya está pendiente: comando descartado.")
            return

        waypoint = {"id": int(msg.id), "command": command}

        if command == COMMAND_MOVE:
            p = msg.position

            # El mensaje trae roll/pitch/yaw en grados; hacia ik_nero va un cuaternión (x, y, z, w)
            roll = math.radians(msg.roll)
            pitch = math.radians(msg.pitch)
            yaw = math.radians(msg.yaw)
            quat = Rotation.from_euler("xyz", [roll, pitch, yaw]).as_quat()

            waypoint["pos"] = (p.x, p.y, p.z)
            waypoint["ori"] = (float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]))

            detail = f"pos={waypoint['pos']} rpy=({msg.roll:.1f}, {msg.pitch:.1f}, {msg.yaw:.1f}) deg"
        else:
            if msg.gripper_width < 0.0:
                self.get_logger().warn(f"Apertura negativa ({msg.gripper_width}): comando descartado.")
                return

            waypoint["gripper_width"] = float(msg.gripper_width)

            detail = f"{100 * waypoint['gripper_width']:.1f} cm"

        self.waypoints_queue.append(waypoint)

        self.get_logger().info(f"Encolado id={waypoint['id']} {command}: {detail} (cola: {len(self.waypoints_queue)})")

    def cancel_waypoint_cb(self, msg):  #? Cancelar por id (0 = cancelar todo)
        waypoint_id = int(msg.data)

        if waypoint_id == 0:
            pending = len(self.waypoints_queue) + (1 if self.active_waypoint is not None else 0)

            self.waypoints_queue.clear()

            self.get_logger().info(f"Cancelación total: {pending} comandos descartados.")

            if self.active_waypoint is not None:
                self.drop_active_waypoint()

            return

        # En la cola: se elimina y nadie se enteró
        for waypoint in list(self.waypoints_queue):
            if waypoint["id"] == waypoint_id:
                self.waypoints_queue.remove(waypoint)

                self.get_logger().info(f"Cancelado id={waypoint_id} (estaba en la cola).")

                return

        # En ejecución: solo se deja de esperar, el brazo sigue su trayectoria
        if self.active_waypoint is not None and self.active_waypoint["id"] == waypoint_id:
            self.drop_active_waypoint()

            return

        self.get_logger().warn(f"No hay ningún comando pendiente con id={waypoint_id}.")

    def estop_cb(self, msg):         #? Parada: vacía la cola y clava el brazo donde está
        pending = len(self.waypoints_queue) + (1 if self.active_waypoint is not None else 0)

        self.waypoints_queue.clear()
        self.active_waypoint = None

        held = self.hold_current_position()

        self.get_logger().error(f"E-STOP: {pending} comandos descartados." + ("" if held else " Sin feedback articular: NO se pudo frenar el brazo."))

        self.next_stage(IDLE)
    def home_cb(self, msg):          #? Volver a la pose inicial: vacía la cola y usa el camino del aborto
        pending = len(self.waypoints_queue) + (1 if self.active_waypoint is not None else 0)
        self.get_logger().warn(f"HOME pedido: {pending} comandos descartados. Volviendo a la pose inicial.")
        self.waypoints_queue.clear()
        self.active_waypoint = None
        self.home_sent = False
        self.next_stage(GOING_HOME, self.move_timeout)
    # ==================================


    def find_waypoint(self, waypoint_id):
        if self.active_waypoint is not None and self.active_waypoint["id"] == waypoint_id:
            return self.active_waypoint

        for waypoint in self.waypoints_queue:
            if waypoint["id"] == waypoint_id:
                return waypoint

        return None

    def send_pose_waypoint(self, waypoint):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"

        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = waypoint["pos"]

        (msg.pose.orientation.x,
         msg.pose.orientation.y,
         msg.pose.orientation.z,
         msg.pose.orientation.w) = waypoint["ori"]

        self.pub_ik_pose.publish(msg)

        self.pos_setpoint = waypoint["pos"]

    def send_gripper_waypoint(self, width):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["gripper"]
        msg.position = [float(width)]

        self.pub_direct.publish(msg)

        self.gripper_setpoint = float(width)

    def gripper_responded(self):
        """True si la pinza ya está en la apertura pedida o se movió hacia ella."""
        if self.gripper_width is None:
            return False

        error = abs(self.gripper_width - self.gripper_setpoint)

        if error < self.gripper_tolerance:
            return True

        if self.gripper_start_width is None:
            return False

        se_movio = abs(self.gripper_width - self.gripper_start_width) > self.gripper_moved
        se_acerco = error < abs(self.gripper_start_width - self.gripper_setpoint)

        return se_movio and se_acerco

    def retry_gripper_waypoint(self):
        """Reenvía la orden de pinza hasta que la pinza responde.

        El driver real a veces ignora una orden suelta: sin esto la etapa se comía el
        gripper_timeout completo sin que la pinza se moviera. Es el mismo latido que
        MOVING hace con la pose, pero acotado a gripper_retry_window.
        """
        if self.gripper_sends is None:
            return

        now = time.monotonic()

        if self.gripper_responded():
            if self.gripper_sends > 1:
                self.get_logger().warn(
                    f"La pinza respondió tras {self.gripper_sends} envíos "
                    f"({1000 * (now - self.t0):.0f} ms): el driver ignoró {self.gripper_sends - 1}."
                )

            self.gripper_sends = None

            return

        if now - self.t0 > self.gripper_retry_window:
            self.get_logger().error(
                f"La pinza no responde a {100 * self.gripper_setpoint:.1f} cm tras "
                f"{self.gripper_sends} envíos ({self.gripper_retry_window:.1f} s)."
            )

            self.gripper_sends = None

            return

        if now - self.gripper_last_send >= self.gripper_retry_period:
            self.send_gripper_waypoint(self.gripper_setpoint)

            self.gripper_last_send = now
            self.gripper_sends += 1

    def hold_current_position(self):
        """Clava el brazo donde está.

        El controlador no tiene setpoint de velocidad: la única forma de frenar un
        movimiento en curso es mandarle como comando directo las articulaciones que
        acabamos de medir. Al ver nombres de joint1..7 en /control/joint_states el
        puente descarta la trayectoria en vuelo (_traj y _jgoal a None) y se queda
        en esa posición.

        Ojo: es una parada por software (pasa por DDS y por este nodo), no un
        enclavamiento de seguridad. En el brazo real existe además el servicio
        emergency_stop de agx_arm_ctrl, que frena con amortiguamiento.
        """
        if self.joint_positions is None:
            return False

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINTS)
        msg.position = list(self.joint_positions)

        # El gripper es otro actuador: si no se le manda su ancho actual, sigue su comando
        if self.gripper_width is not None:
            msg.name.append("gripper")
            msg.position.append(self.gripper_width)

        self.pub_direct.publish(msg)

        return True

    def send_init_pose(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ARM_JOINTS + ["gripper"]
        msg.position = list(INIT_POSE)
        msg.effort = list(INIT_EFFORT)

        self.pub_joints.publish(msg)


    def ik_state_is_stale(self):
        # True si ik_nero no ha publicado /ik/state en ik_timeout (publica a 200 Hz): nodo caído o sin conexión
        if self.ik_state_time is None:
            return True

        return (time.monotonic() - self.ik_state_time) > self.ik_timeout

    def ik_target_matches(self, waypoint):
        # True si el /ik/state recibido corresponde al waypoint activo y no a la pose anterior
        if self.ik_state is None:
            return False

        target = self.ik_state.target
        target_pos = (target.position.x, target.position.y, target.position.z)
        target_ori = (target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w)

        pos_error = math.dist(target_pos, waypoint["pos"])

        # Producto punto entre cuaterniones unitarios (q y -q son la misma rotación, por eso el valor absoluto)
        dot = 0.0
        norm = 0.0
        for i in range(4):
            dot += target_ori[i] * waypoint["ori"][i]
            norm += waypoint["ori"][i] ** 2
        similarity = abs(dot) / math.sqrt(norm)

        return (pos_error < 1e-6) and (similarity > 1.0 - 1e-6)

    def next_stage(self, stage, timeout=None):
        self.stage = stage
        self.t0 = time.monotonic()
        self.stage_timeout = timeout

    def timed_out(self):
        timer_running = self.t0 is not None and self.stage_timeout is not None
        elapsed = time.monotonic() - self.t0 if timer_running else 0.0
        time_exceeded = elapsed > self.stage_timeout

        return timer_running and time_exceeded

    def finish_active_waypoint(self):
        self.active_waypoint = None

        self.next_stage(IDLE)

    def drop_active_waypoint(self):
        waypoint_id = self.active_waypoint["id"]

        self.get_logger().warn(f"Cancelado id={waypoint_id} en ejecución: se deja de esperarlo, pero el brazo sigue la trayectoria que ya tiene el controlador.")

        self.finish_active_waypoint()

    def abort(self, reason):
        """Descarta toda la cola y vuelve a la pose inicial del launch.

        La pose inicial no se manda aquí: al dejar de publicar /ik/desired_pose, ik_nero
        frena una vez (paso nulo en /control/move_j) al cumplirse su timeout, y ese
        mensaje pisaría la pose inicial. Se espera a que ik_nero se detenga (etapa GOING_HOME).
        """
        self.get_logger().warn(reason)
        self.get_logger().warn(f"Rutina abortada: {len(self.waypoints_queue)} comandos descartados. Esperando a que ik_nero frene para volver a la pose inicial.")

        self.waypoints_queue.clear()
        self.active_waypoint = None
        self.home_sent = False

        self.next_stage(GOING_HOME, self.move_timeout)

    def routine_cb(self):
        # ----------------------------------------------------
        # Esperar a que el controlador esté escuchando
        # ----------------------------------------------------
        if self.stage == WAIT_FEEDBACK:
            controller_ready = (
                self.ik_state is not None
                and self.pub_ik_pose.get_subscription_count() > 0
                and self.pub_direct.get_subscription_count() > 0
            )

            if controller_ready:
                self.get_logger().info("ik_nero y controlador detectados. Esperando comandos en /commands/waypoints.")
                self.next_stage(IDLE)

            return

        # ----------------------------------------------------
        # Cola vacía: esperando comandos
        # ----------------------------------------------------
        if self.stage == IDLE:
            if self.waypoints_queue:
                self.active_waypoint = self.waypoints_queue.popleft()

                self.next_stage(SEND_WAYPOINT)

            return

        # ----------------------------------------------------
        # Publicar el comando activo
        # ----------------------------------------------------
        if self.stage == SEND_WAYPOINT:
            waypoint = self.active_waypoint

            if waypoint["command"] == COMMAND_MOVE:
                self.send_pose_waypoint(waypoint)

                self.get_logger().info(f"Ejecutando id={waypoint['id']} move: pos={waypoint['pos']} ori={waypoint['ori']}")

                self.next_stage(MOVING)
            else:
                self.gripper_start_width = self.gripper_width

                self.send_gripper_waypoint(waypoint["gripper_width"])

                self.gripper_sends = 1
                self.gripper_last_send = time.monotonic()

                self.get_logger().info(f"Ejecutando id={waypoint['id']} gripper: {100 * waypoint['gripper_width']:.1f} cm")

                self.next_stage(GRIPPER, self.gripper_timeout)

            return

        # ----------------------------------------------------
        # Esperar la llegada del brazo (la decide ik_nero)
        # ----------------------------------------------------
        if self.stage == MOVING:
            waypoint = self.active_waypoint

            # Latido: ik_nero se detiene si deja de recibir la pose
            self.send_pose_waypoint(waypoint)

            matches = self.ik_target_matches(waypoint)
            state = self.ik_state.state
            elapsed = time.monotonic() - self.t0

            if self.ik_state_is_stale():
                self.abort(f"id={waypoint['id']} move: /ik/state no llega desde hace {self.ik_timeout:.1f} s. ¿Está corriendo ik_nero?")

            elif matches and state == IKState.STATE_REACHED:
                self.get_logger().info(f"Completado id={waypoint['id']} move (error {1000 * self.ik_state.error_pos:.1f} mm).")

                self.finish_active_waypoint()

            elif matches and state == IKState.STATE_NOT_CONVERGED:
                self.abort(
                    f"id={waypoint['id']} move: ik_nero no converge "
                    f"(error {1000 * self.ik_state.error_pos:.1f} mm, {self.ik_state.error_rot:.3f} rad). "
                    f"Pose inalcanzable o brazo cerca de singularidad / límite articular."
                )

            elif (elapsed > self.ik_timeout) and ((not matches) or state in (IKState.STATE_WAITING, IKState.STATE_TIMEOUT)):
                self.abort(f"id={waypoint['id']} move: ik_nero no responde al objetivo (estado '{state}'). Revisa que reciba /feedback/joint_states.")

            return

        # ----------------------------------------------------
        # Esperar que el gripper llegue a la apertura pedida
        # ----------------------------------------------------
        if self.stage == GRIPPER:
            self.retry_gripper_waypoint()

            if self.gripper_width is None:
                return

            error = abs(self.gripper_width - self.gripper_setpoint)

            if error < self.gripper_tolerance:
                self.get_logger().info(f"Completado id={self.active_waypoint['id']} gripper ({100 * self.gripper_width:.1f} cm).")

                self.finish_active_waypoint()

            elif self.timed_out():
                self.abort(
                    f"id={self.active_waypoint['id']} gripper no alcanzó {100 * self.gripper_setpoint:.1f} cm "
                    f"en {self.gripper_timeout:.0f} s (está en {100 * self.gripper_width:.1f} cm)."
                )

            return

        # ----------------------------------------------------
        # Volviendo a la pose inicial tras un fallo
        # ----------------------------------------------------
        if self.stage == GOING_HOME:
            # Primero se espera a que ik_nero esté detenido; si no responde, se manda igual pasado ik_timeout
            if not self.home_sent:
                ik_stopped = (self.ik_state is not None) and (self.ik_state.state in (IKState.STATE_TIMEOUT, IKState.STATE_WAITING))
                waited_enough = (time.monotonic() - self.t0) > self.ik_timeout

                if ik_stopped or waited_enough:
                    self.send_init_pose()
                    self.home_sent = True
                    self.get_logger().info("ik_nero detenido. Enviando pose inicial.")

                    self.next_stage(GOING_HOME, self.move_timeout)  # el plazo para llegar cuenta desde ahora

                return

            if self.joint_positions is None:
                return

            error = max(abs(q - q_init) for q, q_init in zip(self.joint_positions, INIT_POSE))

            if error < self.joint_tolerance:
                self.get_logger().info("Pose inicial recuperada. Esperando comandos en /commands/waypoints.")

                self.next_stage(IDLE)

            elif self.timed_out():
                self.get_logger().error(f"No se recuperó la pose inicial en {self.move_timeout:.0f} s (error {error:.3f} rad). Se aceptan comandos de nuevo igualmente.")

                self.next_stage(IDLE)

            return


def main(args=None):
    rclpy.init(args=args)              
    node = WaypointManager()

    try:
        rclpy.spin(node)               
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
