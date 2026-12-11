#!/usr/bin/env python3
"""Demo de la CBF: la pinza espera baja sobre la cinta y pasa por arriba de los cubos.

Publica directamente /ik/desired_pose a 20 Hz (como el latido de
waypoint_manager, pero sin terminar al llegar), para que ik_nero_cbf siga
activo todo el tiempo y pueda levantar el brazo cuando se acerca un cubo.

La pose de espera deja las puntas de los dedos por debajo de la cara superior
de los cubos: sin la CBF, cada cubo chocaría con la pinza.

Parámetros:
  x, y, z          pose del pinch_site en base_link (m). Por defecto sobre el
                   centro de la cinta, justo delante del brazo.
  patrulla_y       lista de Y (m) que se recorren en orden, cambiando cada
                   periodo_patrulla s. Vacía = pose fija.
  periodo_patrulla s en cada punto de la patrulla.
  transito         true: sube primero a Z_TRANSITO y luego baja (para partir
                   desde home). simulacion_cbf_cinta lo pone en false porque
                   el brazo ya arranca en la pose de espera.
  q_inicial        7 ángulos (rad). Si se da, antes de todo manda UNA orden
                   /control/move_j (la planifica el controlador del brazo) y
                   espera a que /feedback/joint_states llegue a menos de
                   tol_inicial rad. Lo usa cbf_cinta_real.launch.py.

No usa waypoint_manager: no lanzar otra rutina que publique /ik/desired_pose.
/commands/estop detiene la publicación (ik_nero frena por timeout).
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from grupo2_interfaces.msg import IKState
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty

# Centro de la cinta de scene_nero_cbf_cinta.xml: 34 cm del centro del brazo en -x,
# con el brazo a la mitad del lado largo. La pinza espera sobre ese centro.
CINTA_X = -0.34
Y_ESPERA = 0.0
# Pinch a 13 cm: las puntas quedan a ~9.2 cm, por debajo de la cara
# superior del cubo (6.4 cm de banda + 5 cm de cubo = 11.4 cm).
Z_ESPERA = 0.13
# Primero se llega a esta altura (la de tránsito de la pirámide) y luego se baja.
Z_TRANSITO = 0.23
# Pinza hacia abajo: Q_ARRIBA de armar_piramide.py. Con la cinta delante del brazo,
# la orientación de la recogida en cinta (0, .707, 0, .707) deja joint6 en su límite.
Q_PINZA_ABAJO = (0.5, 0.5, -0.5, 0.5)


class EsquivarCubosCinta(Node):
    def __init__(self):
        super().__init__('esquivar_cubos_cinta')
        self.x = float(self.declare_parameter('x', CINTA_X).value)
        self.y = float(self.declare_parameter('y', Y_ESPERA).value)
        self.z = float(self.declare_parameter('z', Z_ESPERA).value)
        self.patrulla = [float(v) for v in self.declare_parameter('patrulla_y', [0.0]).value]
        if self.patrulla == [0.0]:   # ROS no admite listas vacías sin tipo
            self.patrulla = []
        self.periodo = float(self.declare_parameter('periodo_patrulla', 8.0).value)
        if not all(map(math.isfinite, (self.x, self.y, self.z, *self.patrulla))) or self.periodo <= 0:
            raise ValueError('Parametros de pose o patrulla invalidos')

        self.pub = self.create_publisher(PoseStamped, '/ik/desired_pose', 10)
        self.create_subscription(IKState, '/ik/state', self.ik_cb, 10)
        self.create_subscription(Empty, '/commands/estop', self.estop_cb, 10)
        self.detenido = False
        self.estado = None
        self.en_transito = bool(self.declare_parameter('transito', True).value)
        self.indice = 0
        self.t_cambio = self.get_clock().now()
        q0 = [float(v) for v in self.declare_parameter('q_inicial', [0.0]).value]
        self.q_inicial = q0 if len(q0) == 7 else None
        self.tol_inicial = float(self.declare_parameter('tol_inicial', 0.03).value)
        self.timeout_inicial = float(self.declare_parameter('timeout_inicial', 60.0).value)
        self.en_pose_inicial = self.q_inicial is not None
        self.q_med = None
        if self.en_pose_inicial:
            self.pub_move_j = self.create_publisher(JointState, '/control/move_j', 10)
            self.create_subscription(JointState, '/feedback/joint_states', self.joints_cb, 10)
            self.t_inicial = None
            self.envios_inicial = 0
            self.create_timer(0.5, self.ir_a_pose_inicial)
            self.get_logger().info(f'Primero a q_inicial={self.q_inicial} con /control/move_j.')
        self.create_timer(0.05, self.latido)
        destino = f'patrulla en y={self.patrulla} cada {self.periodo:.1f} s' if self.patrulla \
            else f'pose fija ({self.x:.3f}, {self.y:.3f}, {self.z:.3f})'
        self.get_logger().info(f'Esperando cubos sobre la cinta: {destino}. Ctrl+C para terminar.')

    def joints_cb(self, msg):
        if all(f'joint{i}' in msg.name for i in range(1, 8)):
            self.q_med = [msg.position[msg.name.index(f'joint{i}')] for i in range(1, 8)]

    def ir_a_pose_inicial(self):
        if not self.en_pose_inicial or self.detenido:
            return
        if self.q_med is None:
            self.get_logger().info('Esperando /feedback/joint_states...', throttle_duration_sec=5.0)
            return
        ahora = self.get_clock().now().nanoseconds * 1e-9
        if self.t_inicial is None:
            self.t_inicial = ahora
        error = max(abs(a - b) for a, b in zip(self.q_med, self.q_inicial))
        if error < self.tol_inicial:
            self.en_pose_inicial = False
            self.get_logger().info(f'Pose inicial alcanzada (error {error:.3f} rad): empieza la demo.')
            return
        if ahora - self.t_inicial > self.timeout_inicial:
            self.get_logger().error(f'No se llego a q_inicial en {self.timeout_inicial:.0f} s '
                                    f'(error {error:.3f} rad). No se inicia la demo.')
            self.detenido = True
            return
        # La orden se repite pocas veces al principio por si se pierde (como can_module);
        # después no, para no reiniciar la trayectoria planificada.
        if self.envios_inicial < 3:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = [f'joint{i}' for i in range(1, 8)]
            msg.position = list(self.q_inicial)
            self.pub_move_j.publish(msg)
            self.envios_inicial += 1

    def ik_cb(self, msg):
        if msg.state != self.estado:
            self.get_logger().info(f'ik: {msg.state} (error {1000 * msg.error_pos:.1f} mm)')
            self.estado = msg.state
        if (self.en_transito and msg.state == IKState.STATE_REACHED
                and abs(msg.target.position.z - Z_TRANSITO) < 1e-6):
            self.en_transito = False
            self.get_logger().info('Altura de transito alcanzada: bajando a la pose de espera.')

    def estop_cb(self, _msg):
        if not self.detenido:
            self.get_logger().error('E-STOP: se deja de publicar la pose deseada.')
        self.detenido = True

    def y_actual(self):
        if not self.patrulla:
            return self.y
        ahora = self.get_clock().now()
        if (ahora - self.t_cambio).nanoseconds * 1e-9 >= self.periodo:
            self.indice = (self.indice + 1) % len(self.patrulla)
            self.t_cambio = ahora
            self.get_logger().info(f'Patrulla: y={self.patrulla[self.indice]:.3f}')
        return self.patrulla[self.indice]

    def latido(self):
        if self.detenido or self.en_pose_inicial:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.pose.position.x = self.x
        msg.pose.position.y = self.y_actual()
        msg.pose.position.z = Z_TRANSITO if self.en_transito else self.z
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = Q_PINZA_ABAJO
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EsquivarCubosCinta()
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
