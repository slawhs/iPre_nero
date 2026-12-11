#!/usr/bin/env python3
"""Reemplazo de arm_ik_pose_node.py para simulación: misma interfaz, IK con MuJoCo.

No necesita Pinocchio, CasADi ni conda: solo mujoco, numpy y scipy, que ya usa el
simulador. Los tópicos son los mismos que el arm_ik_pose_node original, así que
pub_pose.py y pub_delta_pose.py de QuestArmTeleop se usan sin cambios:

  escucha  /delta_pose             PoseStamped  pose objetivo del TCP (marco base)
  escucha  /feedback/joint_states  JointState   estado del brazo (puente MuJoCo)
  publica  /control/joint_states   JointState   joint1..7 (comando directo al puente)
  publica  /control/move_j         JointState   solo al arrancar: lleva el brazo a la
                                                pose inicial de teleop (joint2=-11°, joint4=90°)

Cadena de suavizado y seguridad (en orden):
  0. Al empezar (A) se exige UN solo publicador de /feedback/joint_states (dos drivers del
     brazo mezclan feedback y duplican comandos); el feedback desordenado se descarta.
  1. Guarda de saltos: si la pose del Quest salta más de max_input_jump_m /
     max_input_jump_deg entre dos mensajes (pérdida de tracking, re-localización),
     el brazo FRENA y la teleop queda bloqueada hasta soltar (B) y volver a empezar (A).
  2. Filtro de la pose (filter_type): One Euro adaptativo (por defecto) o pasa-bajos
     fijo de 2º orden (filter_type:=lowpass, corte lowpass_hz), que suaviza siempre.
  3. Perfil cartesiano del TCP (motion_limiter.CartesianLimiter): velocidad y
     ACELERACIÓN lineal/angular limitadas, con curva de frenado (no se pasa del
     objetivo). Quita el escalonado de un objetivo que llega a 30 Hz con un lazo más
     rápido.
  4. IK (MuJoCo + CBF) sobre ese setpoint suave, en un timer de frecuencia fija.
  5. Limitador articular (motion_limiter.JointLimiter): velocidad y aceleración por
     articulación + margen a los límites. Segunda barrera ante saltos de la IK.
  6. Pasa-bajos de primer orden opcional (output_tau, desactivado por defecto).
  7. Guarda de seguimiento: si el brazo real queda más de max_tracking_error detrás
     del comando durante tracking_error_time (choque, motor deshabilitado), se manda la
     posición medida (el brazo se queda donde está) y la teleop queda bloqueada hasta B -> A.
Al soltar (B) o si deja de llegar /delta_pose, el brazo frena con la aceleración
máxima en vez de pararse de golpe.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

from motion_limiter import CartesianLimiter, JointLimiter
from mujoco_ik import ARM_JOINTS, MujocoArmIK
from pose_filter import PoseDeadband, PoseLowPass, PoseOneEuro


class MujocoIKPoseNode(Node):
    def __init__(self):
        super().__init__("arm_ik_pose_node")

        self.declare_parameter("model_path", "")
        self.declare_parameter("ee_body", "link7")
        self.declare_parameter("base_body", "base_link")
        self.declare_parameter("tool_translation_xyz", [0.1755, 0.0, -0.0235])
        self.declare_parameter("tool_pre_rot_rpy", [0.0, 0.0, 0.0])
        # joint4=120° dejaba el codo a <1° de su límite (2.14 rad): la IK no podía bajar ni acercar
        # el TCP. Con joint4=90° hay holgura para ±15 cm en todas las direcciones.
        self.declare_parameter("initial_q", [0.0, -0.2, 0.0, 1.5708, 0.0, 0.0, 0.0])
        self.declare_parameter("go_to_initial_pose", True)
        self.declare_parameter("w_pos", 1.0)
        self.declare_parameter("w_ori", 0.5)
        self.declare_parameter("damping", 0.05)
        self.declare_parameter("max_iter", 30)
        self.declare_parameter("w_rest", 0.02)
        # límites articulares del comando
        self.declare_parameter("max_joint_speed", 0.6)   # rad/s
        self.declare_parameter("max_joint_accel", 2.0)   # rad/s^2: limita los cambios de velocidad
        self.declare_parameter("joint_limit_margin", 0.03)  # rad antes del límite articular
        self.declare_parameter("warn_pos_error", 0.01)
        # --- perfil cartesiano del TCP ---
        self.declare_parameter("max_lin_speed", 0.15)    # m/s
        self.declare_parameter("max_lin_accel", 0.6)     # m/s^2
        self.declare_parameter("max_ang_speed", 0.8)     # rad/s
        self.declare_parameter("max_ang_accel", 2.0)     # rad/s^2
        # --- anti-temblor ---
        self.declare_parameter("control_rate_hz", 100.0)
        self.declare_parameter("filter_enable", True)
        # one_euro: adaptativo (poco retardo, deja ruido al moverse)
        # lowpass:  pasa-bajos fijo de 2º orden (suaviza siempre, ~2/(2π·0.64·lowpass_hz) s de retardo)
        self.declare_parameter("filter_type", "one_euro")
        self.declare_parameter("lowpass_hz", 1.5)       # corte -3 dB del pasa-bajos [Hz]
        self.declare_parameter("pos_min_cutoff", 1.0)   # Hz; menor = más suave, más retardo
        self.declare_parameter("pos_beta", 2.0)         # Hz por m/s; mayor = menos retardo al moverse
        self.declare_parameter("rot_min_cutoff", 1.0)
        self.declare_parameter("rot_beta", 0.5)
        # zona muerta tras el filtro: con la mano quieta el objetivo no se mueve (0 = sin zona)
        self.declare_parameter("pos_deadband", 0.003)   # m
        self.declare_parameter("rot_deadband_deg", 1.5)
        self.declare_parameter("output_tau", 0.0)       # s; 0 = desactivado (los perfiles ya suavizan; con dt
        # variable un pasa-bajos mete ondulación en la velocidad)
        self.declare_parameter("stale_timeout", 0.3)    # s sin /delta_pose = teleop detenida
        # --- guardas de seguridad ---
        self.declare_parameter("max_input_jump_m", 0.12)     # salto de la pose del Quest entre mensajes
        self.declare_parameter("max_input_jump_deg", 60.0)
        # rad entre comando y brazo real, sostenido tracking_error_time s. El servo siempre va
        # algo atrás del comando (en la simulación la muñeca, kp=10, hasta ~0.3 rad a 1 rad/s):
        # un choque se nota como un error que crece y se mantiene, no como un pico.
        self.declare_parameter("max_tracking_error", 0.5)
        self.declare_parameter("tracking_error_time", 0.25)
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
        self.warn_err = float(gp("warn_pos_error"))
        self.cart = CartesianLimiter(gp("max_lin_speed"), gp("max_lin_accel"),
                                     gp("max_ang_speed"), gp("max_ang_accel"))
        self.joints = JointLimiter(self.ik.lo, self.ik.hi, gp("max_joint_speed"),
                                   gp("max_joint_accel"), gp("joint_limit_margin"))
        self.max_jump_m = float(gp("max_input_jump_m"))
        self.max_jump_rad = np.radians(float(gp("max_input_jump_deg")))
        self.max_track_err = float(gp("max_tracking_error"))
        self.track_err_time = float(gp("tracking_error_time"))
        self.track_bad_since = None

        self.q_fb = None        # último feedback
        self.q_out = None       # último comando publicado
        self.t_cmd = None
        self.raw_last = None    # última pose cruda del Quest (guarda de saltos)
        self.t_msg = None       # instante del último /delta_pose (aunque se descarte)
        self.fault = None       # motivo del bloqueo; None = sin falla
        self.braking = False
        self.t_cart_stopped = None  # cuándo el setpoint cartesiano quedó quieto al frenar
        self.rate = max(float(gp("control_rate_hz")), 1.0)
        self.filter_enable = bool(gp("filter_enable"))
        filter_type = str(gp("filter_type")).strip().lower()
        if filter_type == "lowpass":
            self.filt = PoseLowPass(float(gp("lowpass_hz")))
            filt_desc = f"pasa-bajos 2º orden a {float(gp('lowpass_hz')):.2f} Hz"
        elif filter_type == "one_euro":
            self.filt = PoseOneEuro(float(gp("pos_min_cutoff")), float(gp("pos_beta")),
                                    float(gp("rot_min_cutoff")), float(gp("rot_beta")))
            filt_desc = "One Euro"
        else:
            raise ValueError(f"filter_type='{filter_type}' no válido: usa 'one_euro' o 'lowpass'.")
        self.deadband = PoseDeadband(float(gp("pos_deadband")),
                                     np.radians(float(gp("rot_deadband_deg"))))
        if not self.filter_enable:
            filt_desc = "desactivado"
        filt_desc += (f" + zona muerta {float(gp('pos_deadband')) * 1000:.1f} mm / "
                      f"{float(gp('rot_deadband_deg')):.1f}°")
        self.get_logger().info(f"Filtro de la pose del Quest: {filt_desc}")
        self.output_tau = float(gp("output_tau"))
        self.stale = float(gp("stale_timeout"))
        self.target = None      # (p, R) ya filtrados
        self.t_target = None    # instante (reloj del nodo) del último /delta_pose
        self.init_done = not gp("go_to_initial_pose")
        self.last_warn = 0.0

        self.pub_cmd = self.create_publisher(JointState, gp("pin_joint_status_topic"), 10)
        self.pub_move_j = self.create_publisher(JointState, gp("move_j_topic"), 10)
        # error de posición de la IK [m]: mujoco_mirror pinta el objetivo en rojo si no se alcanza
        self.pub_err = self.create_publisher(Float32, "/ik_pos_error", 10)
        self.feedback_topic = gp("feedback_joint_topic")
        self.fb_stamp = None    # sello del último feedback aceptado
        self.create_subscription(JointState, self.feedback_topic, self.feedback_cb, 10)
        self.create_subscription(PoseStamped, gp("pose_stamped_topic"), self.pose_cb, 10)
        self.create_timer(0.5, self.initial_pose_timer)
        self.create_timer(1.0 / self.rate, self.control_loop)

        self.get_logger().info(
            f"IK MuJoCo lista. Modelo={model_path}, entrada={gp('pose_stamped_topic')}, "
            f"salida={gp('pin_joint_status_topic')}")

    # ------------------------------------------------------------------ feedback
    def feedback_cb(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in ARM_JOINTS):
            # descartar muestras más viejas que la última aceptada (llegan desordenadas si
            # hay dos publicadores o la red las retrasa): si no, el estado salta hacia atrás
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if stamp > 0.0:
                if self.fb_stamp is not None and stamp < self.fb_stamp:
                    return
                self.fb_stamp = stamp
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
        """Guarda de saltos + filtro; la IK corre en control_loop (frecuencia fija)."""
        if self.q_fb is None:
            self.get_logger().warn("Sin /feedback/joint_states todavía.", throttle_duration_sec=2.0)
            return
        if not self.init_done:
            self.get_logger().warn("El brazo aún va a la pose inicial.", throttle_duration_sec=2.0)
            return

        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        o = msg.pose.orientation
        quat = np.array([o.x, o.y, o.z, o.w])
        if not np.all(np.isfinite(p)) or not np.all(np.isfinite(quat)) or np.linalg.norm(quat) < 1e-6:
            self.get_logger().warn("Pose no válida en /delta_pose; se descarta.", throttle_duration_sec=1.0)
            return
        R = Rotation.from_quat(quat).as_matrix()

        now = self.get_clock().now().nanoseconds * 1e-9
        new_session = self.t_msg is None or now - self.t_msg > self.stale
        self.t_msg = now
        if new_session:
            # teleop (re)iniciada: no arrastrar estado viejo; un bloqueo se libera aquí
            if self.fault is not None:
                self.get_logger().info("Teleop reiniciada: bloqueo liberado.")
            self.fault = None
            self.filt.reset()
            self.deadband.reset()
            self.raw_last = None
        if self.fault is not None:
            return
        if new_session:
            n_pub = self.count_publishers(self.feedback_topic)
            if n_pub > 1:
                self.latch(f"{n_pub} nodos publican {self.feedback_topic}: ¿hay dos drivers del brazo "
                           f"(nero_can_ctrl + start_driver:=true)? Deja uno solo")
                return

        # guarda de saltos sobre la pose cruda
        if self.raw_last is not None:
            jump_p = float(np.linalg.norm(p - self.raw_last[0]))
            jump_r = float(np.linalg.norm(Rotation.from_matrix(R @ self.raw_last[1].T).as_rotvec()))
            if jump_p > self.max_jump_m or jump_r > self.max_jump_rad:
                self.latch(f"salto en la pose del Quest ({jump_p * 100:.1f} cm, "
                           f"{np.degrees(jump_r):.0f}°): ¿se perdió el tracking?")
                return
        self.raw_last = (p, R)

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = stamp if stamp > 0.0 else now
        if self.filter_enable:
            p, R = self.filt(t, p, R)
        p, R = self.deadband(p, R)
        self.target = (p, R)
        self.t_target = now
        # un objetivo nuevo cancela el frenado: se sigue desde el estado actual (continuo)
        self.braking = False
        self.t_cart_stopped = None

    def latch(self, reason, hold_feedback=False):
        """Bloquea la teleop. hold_feedback: el brazo se queda donde está medido;
        si no, frena con la aceleración máxima."""
        self.fault = reason
        self.target = None
        self.get_logger().error(f"TELEOP BLOQUEADA - {reason}. Suelta (B) y vuelve a empezar (A).")
        if hold_feedback and self.q_fb is not None:
            self.publish(self.q_fb)
            self.stop_motion()
        else:
            self.braking = self.cart.active

    def stop_motion(self):
        self.t_cart_stopped = None
        self.cart.clear()
        self.joints.clear()
        self.q_out = None
        self.t_cmd = None
        self.braking = False

    def publish(self, q, stamp=None):
        out = JointState()
        out.header.stamp = (stamp or self.get_clock().now()).to_msg()
        out.name = list(ARM_JOINTS)
        out.position = [float(x) for x in q]
        self.pub_cmd.publish(out)

    def control_loop(self):
        if self.q_fb is None or not self.init_done:
            return
        stamp = self.get_clock().now()
        now = stamp.nanoseconds * 1e-9

        if self.target is not None and now - self.t_target > self.stale:
            # se soltó B o se cortó el flujo: frenar suavemente
            self.target = None
            self.braking = self.cart.active
        if self.target is None and not self.braking:
            if self.cart.active:
                self.stop_motion()
            return

        if self.t_cmd is None:
            dt = 1.0 / self.rate
        else:
            # dt REAL: si un ciclo se atrasa, el timer dispara el siguiente antes de tiempo
            # (a veces 2-3 ms después); con un dt mínimo fijo ese ciclo avanzaría de más y la
            # velocidad real superaría el límite. Solo se acota por arriba (pausas largas).
            dt = float(np.clip(now - self.t_cmd, 1e-4, 2.0 / self.rate))
            if dt < 1e-3:
                return

        if not self.cart.active:
            # arranque: todo parte del estado medido, en reposo
            self.joints.reset(self.q_fb)
            self.cart.reset(*self.ik.fk(self.q_fb))
            self.q_out = self.q_fb.copy()

        if self.braking:
            p, R, cart_stopped = self.cart.brake(dt)
        else:
            p, R = self.cart.step(*self.target, dt)
            cart_stopped = False

        q_ik, err_p, err_o = self.ik.solve(p, R, self.joints.q)
        if not np.all(np.isfinite(q_ik)):
            self.get_logger().error("IK devolvió valores no finitos; se descarta.")
            q_ik = self.joints.q
        self.pub_err.publish(Float32(data=float(err_p)))
        q_lim = self.joints.step(q_ik, dt)
        if self.braking and cart_stopped:
            # fin del frenado: articulaciones casi quietas. La IK puede seguir moviendo el
            # codo muy despacio en el espacio nulo, así que no se exige velocidad cero;
            # y como respaldo, 1 s después de que el setpoint cartesiano se detuvo.
            if self.t_cart_stopped is None:
                self.t_cart_stopped = now
            if np.max(np.abs(self.joints.v)) < 0.02 or now - self.t_cart_stopped > 1.0:
                self.get_logger().info("Brazo detenido.")
                self.stop_motion()
                return

        # suavizado articular de primer orden (no rompe los límites: promedio convexo)
        if self.output_tau > 0.0:
            a = 1.0 - np.exp(-dt / self.output_tau)
            q = self.q_out + a * (q_lim - self.q_out)
        else:
            q = q_lim

        if err_p > self.warn_err and now - self.last_warn > 1.0:
            self.last_warn = now
            self.get_logger().warn(
                f"Objetivo fuera de alcance: error {err_p * 100:.1f} cm / {np.degrees(err_o):.1f}°")

        track = float(np.max(np.abs(q - self.q_fb)))
        if track <= self.max_track_err:
            self.track_bad_since = None
        elif self.track_bad_since is None:
            self.track_bad_since = now
        elif now - self.track_bad_since >= self.track_err_time:
            self.track_bad_since = None
            self.latch(f"el brazo no sigue el comando (error {track:.2f} rad > "
                       f"{self.max_track_err:.2f} durante {self.track_err_time:.2f} s)",
                       hold_feedback=True)
            return

        self.publish(q, stamp)   # sello = instante del ciclo (el de dt), no el de fin de la IK
        self.q_out, self.t_cmd = q, now


def main(args=None):
    rclpy.init(args=args)
    node = MujocoIKPoseNode()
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
