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
"""

import math
import time

import mujoco
import numpy as np
import rclpy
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
        super().__init__()

        self.declare_parameter('cbf_enable', True)
        self.declare_parameter('cbf_altura', 0.075)          # m sobre el centro del cubo (cubo de 5 cm: 5 cm libres sobre su cara superior)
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
        self.get_logger().info(
            f'CBF {"activa" if self.cbf_enable else "DESACTIVADA"}: colina H={self.cbf_altura:.3f} m, '
            f'sigma={self.cbf_sigma:.3f} m, gamma={self.cbf_gamma:.1f} 1/s, '
            f'{len(self.cbf_puntos)} puntos de control. Obstaculos en /cbf/obstaculos.')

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

    def inverse_kinematics(self):
        if (self.joints_state is None) or (self.desired_pose is None):
            return

        error = self.compute_error()   # deja self.data en la configuración actual
        self.stalled = self.verify_stall()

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
