#!/usr/bin/env python3
"""ik_nero + CBF dinámica: el brazo sigue /ik/desired_pose y pasa por arriba de los cubos.

Es el mismo nodo ik_nero (mismos tópicos, estados y guardas de singularidad y
límites articulares). La única diferencia es que el paso articular de cada
ciclo pasa por un filtro CBF (grupo2_pkg/cbf_cinta.py) antes de publicarse en
/control/move_j: si algún punto del brazo se acerca a un cubo de la cinta, el
paso se corrige lo mínimo necesario para quedar por encima de él.

Obstáculos:
  escucha  /cbf/obstaculos  std_msgs/Float64MultiArray
           [x, y, z, vx, vy, vz] por cubo, en base_link (m, m/s).
           Una lista vacía = sin cubos. La publica el simulador
           (mujoco_cbf_cinta.py); en el robot real la tendría que publicar
           un estimador a partir del sensor de proximidad.

Mientras la CBF corrige el paso, el error a la pose deseada puede crecer: no
se cuenta como estancamiento, para que ik_nero no declare not_converged
mientras espera a que pase el cubo.

Sin obstáculos recientes (cbf_timeout_obstaculos) el nodo deja de filtrar y
avisa: es una ayuda de simulación, no un sistema de seguridad.

Salida para el brazo real (limitar_salida:=true, la usa cbf_cinta_real.launch.py):
  ik_nero publica q_medido + paso, con pasos de hasta max_step_joint. El
  seguidor de MuJoCo lo suaviza, pero el driver real con fast_mode (move_js)
  responde sin planificar. Con limitar_salida, el comando es un estado propio
  que sigue a un objetivo con perfil limitado (como JointLimiter de la teleop real):
    objetivo = q_medido + paso + corrección
    velocidad deseada = (objetivo - q_comando) / tau_salida,
    recortada a max_joint_speed y con aceleración <= max_joint_accel por articulación.
  corrección compensa la caída estática del brazo real (move_js no tiene integral:
  el brazo queda algo por debajo del comando y, sin corrección, el IK se estanca
  a ~1 cm y declara not_converged). Es una integral LENTA (ki_caida) y ACOTADA
  (max_caida) del paso, que solo se acumula cerca del objetivo (error entre
  zona_muerta y zona_integral tolerancias) y nunca con la CBF activa. La zona
  muerta evita que, con la fricción del brazo, el comando oscile en el punto de
  llegada; integrar todo el comando (sin anclarlo a q_medido) oscilaba así.
  Con tau_salida = cbf_tau se conserva el modelo paso -> velocidad de la CBF.
  Un paso nulo (e-stop, timeout, not_converged, guarda) congela el comando donde
  está (no lo lleva a la posición medida: con la caída, el brazo bajaría un poco
  cada vez). Si el comando y el brazo se separan más de
  max_tracking_error durante tracking_error_time (choque, brazo frenado),
  el nodo se bloquea hasta reiniciarlo.
  salida_topic elige el tópico (/control/move_j por defecto; /control/joint_states
  con el driver en fast_mode).
  pinza_ancho (m, >= 0) agrega 'gripper' a los primeros mensajes para fijar la
  pinza (0.0 = cerrada, como la modela la CBF). < 0: no se toca la pinza.
"""

import math
import time

import mujoco
import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64MultiArray

from grupo2_pkg import cbf_cinta
from grupo2_pkg.ik_nero import IK_Nero

# Puntos de control del brazo que no pueden entrar a la colina de un cubo.
# Sitios: (nombre, None). Cuerpos: origen del cuerpo.
CBF_SITIOS = ('tip_site', 'pinch_site')
CBF_CUERPOS = ('link6', 'link7', 'gripper_link1', 'gripper_link2')


class IK_Nero_CBF(IK_Nero):
    def __init__(self):
        self.obstaculos = []
        self.t_obstaculos = None
        self.cbf_activo = False
        self.cbf_infactible = False
        self.ultimo_aviso = 0.0
        self.q_cmd = None          # limitador de salida: comando y velocidad articulares
        self.v_cmd = None
        self.t_cmd = None
        self.t_desvio = None
        self.bloqueado = False
        super().__init__()

        self.declare_parameter('cbf_enable', True)
        self.declare_parameter('cbf_altura', 0.1)          # m sobre el centro del cubo (cubo de 5 cm: 5 cm libres sobre su cara superior)
        self.declare_parameter('cbf_sigma', 0.06)            # m, ancho de la colina
        self.declare_parameter('cbf_gamma', 5.0)             # 1/s, qué tan rápido se deja acercar a la frontera
        self.declare_parameter('cbf_tau', 0.1)               # s, constante del seguidor de move_j (paso -> velocidad)
        self.declare_parameter('cbf_anticipacion', 0.25)     # s, la colina se adelanta v * anticipacion
        self.declare_parameter('cbf_radio_activacion', 0.25)  # m en planta: más lejos no se restringe
        self.declare_parameter('cbf_h_activacion', 0.10)     # m: con h mayor no se restringe
        self.declare_parameter('cbf_timeout_obstaculos', 0.5)  # s sin /cbf/obstaculos -> no se filtra

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cbf_enable = bool(gp('cbf_enable'))
        self.cbf_altura = float(gp('cbf_altura'))
        self.cbf_sigma = float(gp('cbf_sigma'))
        self.cbf_gamma = float(gp('cbf_gamma'))
        self.cbf_tau = float(gp('cbf_tau'))
        self.cbf_anticipacion = float(gp('cbf_anticipacion'))
        self.cbf_radio = float(gp('cbf_radio_activacion'))
        self.cbf_h_act = float(gp('cbf_h_activacion'))
        self.cbf_timeout = float(gp('cbf_timeout_obstaculos'))
        if min(self.cbf_altura, self.cbf_sigma, self.cbf_gamma, self.cbf_tau, self.cbf_radio) <= 0:
            raise ValueError('cbf_altura, cbf_sigma, cbf_gamma, cbf_tau y cbf_radio_activacion deben ser > 0')

        self.cbf_puntos = [('site', self.model.site(s).id) for s in CBF_SITIOS]
        self.cbf_puntos += [('body', self.model.body(b).id) for b in CBF_CUERPOS]
        self.jacp_cbf = np.zeros((3, self.model.nv))
        self.jacr_cbf = np.zeros((3, self.model.nv))

        self.create_subscription(Float64MultiArray, '/cbf/obstaculos', self.obstaculos_cb, 10)
        # Posición MEDIDA del pinch (FK de /feedback/joint_states): el estimador la usa
        # para descartar los ecos de la pinza donde realmente está.
        self.pub_pinza = self.create_publisher(PointStamped, '/cbf/pinza', 10)
        self.get_logger().info(
            f'CBF {"activa" if self.cbf_enable else "DESACTIVADA"}: colina H={self.cbf_altura:.3f} m, '
            f'sigma={self.cbf_sigma:.3f} m, gamma={self.cbf_gamma:.1f} 1/s, '
            f'{len(self.cbf_puntos)} puntos de control. Obstaculos en /cbf/obstaculos.')

    # ------------------------------------------------------- salida al brazo
    def setup_parameters(self):
        super().setup_parameters()
        self.declare_parameter('salida_topic', '/control/move_j')
        self.declare_parameter('limitar_salida', False)
        self.declare_parameter('max_joint_speed', 0.5)       # rad/s por articulación
        self.declare_parameter('max_joint_accel', 2.0)       # rad/s^2 por articulación
        self.declare_parameter('tau_salida', 0.1)            # s, (objetivo - comando) / tau = velocidad deseada
        self.declare_parameter('max_tracking_error', 0.3)    # rad entre comando y brazo; 0 = sin guarda
        self.declare_parameter('tracking_error_time', 0.25)  # s sostenido para bloquear
        self.declare_parameter('pinza_ancho', -1.0)          # m; < 0 = no tocar la pinza
        self.declare_parameter('ki_caida', 1.0)              # 1/s, rapidez de la corrección de caída
        self.declare_parameter('max_caida', 0.05)            # rad por articulación, cota de la corrección
        self.declare_parameter('zona_muerta', 0.5)           # en tolerancias de error_pos_th/error_rot_th
        self.declare_parameter('zona_integral', 5.0)         # en tolerancias: más lejos no se corrige
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.salida_topic = str(gp('salida_topic'))
        self.limitar_salida = bool(gp('limitar_salida'))
        self.max_joint_speed = float(gp('max_joint_speed'))
        self.max_joint_accel = float(gp('max_joint_accel'))
        self.tau_salida = float(gp('tau_salida'))
        self.max_tracking_error = float(gp('max_tracking_error'))
        self.tracking_error_time = float(gp('tracking_error_time'))
        self.pinza_ancho = float(gp('pinza_ancho'))
        self.ki_caida = float(gp('ki_caida'))
        self.max_caida = float(gp('max_caida'))
        self.zona_muerta = float(gp('zona_muerta'))
        self.zona_integral = float(gp('zona_integral'))
        self.caida = np.zeros(7)
        self.envios_pinza = 0
        if min(self.max_joint_speed, self.max_joint_accel, self.tau_salida) <= 0:
            raise ValueError('max_joint_speed, max_joint_accel y tau_salida deben ser > 0')

    def init_communications(self):
        super().init_communications()
        if self.salida_topic != '/control/move_j':
            self.destroy_publisher(self.control_joints_pub)
            self.control_joints_pub = self.create_publisher(JointState, self.salida_topic, 10)
        if self.limitar_salida:
            self.get_logger().info(
                f'Salida limitada en {self.salida_topic}: {self.max_joint_speed:.2f} rad/s, '
                f'{self.max_joint_accel:.2f} rad/s^2, tau={self.tau_salida:.2f} s, '
                f'guarda de seguimiento {self.max_tracking_error:.2f} rad.')

    def update_desired_pose_cb(self, msg):
        if self.bloqueado:
            return  # tras un error de seguimiento no se acepta ningún objetivo
        super().update_desired_pose_cb(msg)

    def publish_control_joints(self, step):
        if not self.limitar_salida:
            return super().publish_control_joints(step)
        ahora = time.monotonic()
        q_med = self.joints_state
        lo = self.model.jnt_range[:7, 0] + self.joint_limit_margin
        hi = self.model.jnt_range[:7, 1] - self.joint_limit_margin
        if self.q_cmd is None:
            self.q_cmd = q_med.copy()
            self.v_cmd = np.zeros(7)
        elif self.bloqueado or not np.any(step):
            # Paso nulo = detener: el comando se congela donde está.
            self.v_cmd = np.zeros(7)
        else:
            dt = min(max(ahora - self.t_cmd, 1e-4), 0.02)
            if self.error_pos_norm is not None and not self.cbf_activo:
                e = max(self.error_pos_norm / self.error_pos_th, self.error_rot_norm / self.error_rot_th)
                if self.zona_muerta < e < self.zona_integral:
                    self.caida = np.clip(self.caida + self.ki_caida * step * dt, -self.max_caida, self.max_caida)
            objetivo = np.clip(q_med + step + self.caida, lo, hi)
            v_des = np.clip((objetivo - self.q_cmd) / self.tau_salida, -self.max_joint_speed, self.max_joint_speed)
            a = self.max_joint_accel * dt
            self.v_cmd = self.v_cmd + np.clip(v_des - self.v_cmd, -a, a)
            q_nuevo = self.q_cmd + self.v_cmd * dt
            fuera = (q_nuevo < lo) | (q_nuevo > hi)
            self.v_cmd[fuera] = 0.0
            self.q_cmd = np.clip(q_nuevo, lo, hi)
            self.vigilar_seguimiento(q_med, ahora)
        self.t_cmd = ahora

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = self.q_cmd.tolist()
        if self.pinza_ancho >= 0 and self.envios_pinza < 20:
            # Pocas veces: el driver llama gripper.move() con cada mensaje que trae 'gripper'.
            msg.name.append('gripper')
            msg.position.append(self.pinza_ancho)
            self.envios_pinza += 1
        self.control_joints_pub.publish(msg)

    def vigilar_seguimiento(self, q_med, ahora):
        if self.max_tracking_error <= 0:
            return
        desvio = float(np.max(np.abs(self.q_cmd - q_med)))
        if desvio <= self.max_tracking_error:
            self.t_desvio = None
            return
        if self.t_desvio is None:
            self.t_desvio = ahora
        elif ahora - self.t_desvio > self.tracking_error_time:
            self.get_logger().error(
                f'BLOQUEADO - el brazo no sigue al comando ({desvio:.2f} rad durante '
                f'{self.tracking_error_time:.2f} s): posible choque. Reiniciar el nodo para continuar.')
            self.bloqueado = True
            self.desired_pose = None
            self.heartbeat = False
            self.q_cmd = q_med.copy()   # una sola vez: deja de empujar contra lo que lo frena
            self.v_cmd = np.zeros(7)

    # ------------------------------------------------------------ obstáculos
    def obstaculos_cb(self, msg):
        datos = list(msg.data)
        if len(datos) % 6 != 0:
            self.get_logger().warn(f'/cbf/obstaculos con {len(datos)} valores (no multiplo de 6): descartado.')
            return
        obs = []
        for i in range(0, len(datos), 6):
            c = np.array(datos[i:i + 3])
            v = np.array(datos[i + 3:i + 6])
            if np.all(np.isfinite(c)) and np.all(np.isfinite(v)):
                obs.append((c, v))
        self.obstaculos = obs
        self.t_obstaculos = time.monotonic()

    def obstaculos_vigentes(self):
        if self.t_obstaculos is None:
            return []
        edad = time.monotonic() - self.t_obstaculos
        if edad > self.cbf_timeout:
            self.avisar(f'CBF - /cbf/obstaculos sin datos hace {edad:.1f} s: no se filtra.')
            return []
        # Extrapolar a ahora (el sim publica a 50 Hz, el control corre a 200 Hz).
        # Con tope: v está en tiempo simulado y edad en tiempo de pared; si el
        # simulador va más lento que el tiempo real, extrapolar todo adelantaría la colina.
        dt = min(edad, 0.05)
        return [(c + v * dt, v) for c, v in self.obstaculos]

    def avisar(self, texto, periodo=2.0):
        ahora = time.monotonic()
        if ahora - self.ultimo_aviso > periodo:
            self.get_logger().warn(texto)
            self.ultimo_aviso = ahora

    # ------------------------------------------------------------------ CBF
    def puntos_control(self):
        """[(posicion, Jp 3x7)] con self.data en la configuración actual."""
        puntos = []
        for tipo, i in self.cbf_puntos:
            if tipo == 'site':
                p = self.data.site_xpos[i].copy()
                mujoco.mj_jacSite(self.model, self.data, self.jacp_cbf, self.jacr_cbf, i)
            else:
                p = self.data.xpos[i].copy()
                mujoco.mj_jacBody(self.model, self.data, self.jacp_cbf, self.jacr_cbf, i)
            puntos.append((p, self.jacp_cbf[:, :7].copy()))
        return puntos

    def filtro_cbf(self, step):
        obstaculos = self.obstaculos_vigentes() if self.cbf_enable else []
        activo = False
        infactible = False
        if obstaculos:
            a, b, h_min = cbf_cinta.restricciones(
                self.puntos_control(), obstaculos, self.cbf_altura, self.cbf_sigma,
                self.cbf_gamma, self.cbf_tau, self.cbf_anticipacion, self.cbf_radio, self.cbf_h_act)
            step, activo, factible = cbf_cinta.filtrar(step, a, b)
            infactible = not factible
            if h_min < 0.0:
                self.avisar(f'CBF - brazo dentro de la colina de un cubo (h={1000 * h_min:.1f} mm).')

        if activo and not self.cbf_activo:
            self.get_logger().info('CBF - cubo cerca: corrigiendo trayectoria por arriba.')
        if self.cbf_activo and not activo:
            self.get_logger().info('CBF - zona libre: vuelve a la pose deseada.')
        if infactible and not self.cbf_infactible:
            self.get_logger().warn('CBF - restricciones sin solucion: se aleja de todas las colinas.')
        self.cbf_activo = activo
        self.cbf_infactible = infactible
        return step

    # ------------------------------------------------- sobrescrito de ik_nero
    def verify_stall(self):
        # Mientras la CBF desvía el brazo, alejarse del objetivo es lo esperado.
        if self.cbf_activo:
            self.best_error = None
            self.stalled_cycles = 0
            return False
        return super().verify_stall()

    def reset_progress(self):
        # Con un objetivo que cambia en cada mensaje (barrer_cinta), ik_nero borraba el error
        # y el estado oscilaba moving <-> waiting cada 50 ms. Se conserva el último error.
        e_pos, e_rot = self.error_pos_norm, self.error_rot_norm
        super().reset_progress()
        self.error_pos_norm, self.error_rot_norm = e_pos, e_rot

    def inverse_kinematics(self):
        if (self.joints_state is None) or (self.desired_pose is None):
            return

        error = self.compute_error()   # deja self.data en la configuración actual
        self.stalled = self.verify_stall()
        pinza = PointStamped()
        pinza.header.stamp = self.get_clock().now().to_msg()
        pinza.header.frame_id = 'base_link'
        (pinza.point.x, pinza.point.y, pinza.point.z) = map(float, self.data.site_xpos[self.pinch_site_id])
        self.pub_pinza.publish(pinza)

        mujoco.mj_jacSite(self.model, self.data, self.jacp, self.jacr, self.pinch_site_id)
        jac = np.vstack([self.jacp, self.jacr])[:, :7]

        step = np.linalg.pinv(jac) @ error * self.alpha

        step_norm = np.linalg.norm(step)
        if step_norm > self.max_step_joint:
            step = step * (self.max_step_joint / step_norm)

        step = self.filtro_cbf(step)

        step_norm = np.linalg.norm(step)
        if not math.isfinite(step_norm):
            return np.zeros(7)
        if step_norm > self.max_step_joint:
            step = step * (self.max_step_joint / step_norm)

        if not self.safe_constraints(jac, step):
            return np.zeros(7)

        return step


def main(args=None):
    rclpy.init(args=args)
    node = IK_Nero_CBF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
