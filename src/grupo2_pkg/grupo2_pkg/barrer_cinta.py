#!/usr/bin/env python3
"""Versión 2 de la demo de la CBF: la pinza barre la cinta a velocidad constante.

Igual que esquivar_cubos_cinta (misma pose inicial, tránsito, altura y
orientación), pero la Y del pinch va y vuelve entre y_min e y_max a
v_barrido m/s (onda triangular). La CBF sigue levantando la pinza sobre
los cubos mientras barre.

Publica además /cbf/y_brazo (std_msgs/Float64), la Y comandada de la pinza,
para que estimador_cubos_sensor ignore los ecos de la pinza donde esté.

Parámetros nuevos (los demás, como esquivar_cubos_cinta):
  y_min, y_max   extremos del barrido (m, base_link)
  v_barrido      velocidad a lo largo de la cinta (m/s)
"""

import rclpy
from std_msgs.msg import Float64

from grupo2_pkg.esquivar_cubos_cinta import EsquivarCubosCinta


class BarrerCinta(EsquivarCubosCinta):
    def __init__(self):
        super().__init__()
        self.y_min = float(self.declare_parameter('y_min', -0.15).value)
        self.y_max = float(self.declare_parameter('y_max', 0.15).value)
        self.v_barrido = float(self.declare_parameter('v_barrido', 0.03).value)
        if not self.y_min < self.y_max or self.v_barrido <= 0:
            raise ValueError('Barrido invalido: y_min < y_max y v_barrido > 0')
        self.pub_y = self.create_publisher(Float64, '/cbf/y_brazo', 10)
        self.t0 = None   # empieza a barrer al llegar a la altura de espera
        self.get_logger().info(f'Barrido entre y={self.y_min:.3f} e y={self.y_max:.3f} '
                               f'a {self.v_barrido:.3f} m/s.')

    def y_actual(self):
        # Antes de empezar (tránsito o pose inicial) se va al punto de partida, y = self.y.
        if self.en_transito or self.en_pose_inicial:
            return min(max(self.y, self.y_min), self.y_max)
        ahora = self.get_clock().now().nanoseconds * 1e-9
        y0 = min(max(self.y, self.y_min), self.y_max)
        if self.t0 is None:
            # Desfase para que el barrido parta desde y0 hacia +y sin salto.
            self.t0 = ahora - (y0 - self.y_min) / self.v_barrido
            self.get_logger().info('Empieza el barrido.')
        largo = self.y_max - self.y_min
        s = (self.v_barrido * (ahora - self.t0)) % (2.0 * largo)
        return self.y_min + (s if s <= largo else 2.0 * largo - s)

    def latido(self):
        super().latido()
        if not (self.detenido or self.en_pose_inicial):
            self.pub_y.publish(Float64(data=float(self.y_actual())))


def main(args=None):
    rclpy.init(args=args)
    node = BarrerCinta()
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
