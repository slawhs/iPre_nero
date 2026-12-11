#!/usr/bin/env python3
"""Cubos virtuales para probar la CBF con el brazo real sin nada físico con qué chocar.

Publica /cbf/obstaculos (std_msgs/Float64MultiArray, [x, y, z, vx, vy, vz] por
cubo, base_link) como si pasaran cubos por la cinta: uno cada `periodo` s,
desde y_entrada hasta y_fin a `velocidad` m/s. El brazo los esquiva igual que
a los estimados por el sensor, pero si algo falla no golpea nada.

Etapa 3 de cbf_cinta_real.launch.py (obstaculos:=virtual).
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class CubosVirtuales(Node):
    def __init__(self):
        super().__init__('cubos_virtuales')
        p = {
            'velocidad': 0.03,     # m/s
            'periodo': 10.0,       # s entre cubos
            'retardo': 5.0,        # s antes del primer cubo
            'cinta_x': -0.34,
            'cinta_z': 0.064,
            'lado_cubo': 0.05,
            'y_entrada': -0.30,
            'y_fin': 0.347,
        }
        for k, v in p.items():
            setattr(self, k, float(self.declare_parameter(k, v).value))
        if self.velocidad <= 0 or self.periodo <= 0 or self.y_fin <= self.y_entrada:
            raise ValueError('Parametros de cubos virtuales invalidos')
        self.t0 = self.ahora() + self.retardo
        self.pub = self.create_publisher(Float64MultiArray, '/cbf/obstaculos', 10)
        self.create_timer(0.02, self.publicar)
        self.get_logger().info(
            f'Cubos virtuales a {self.velocidad:.3f} m/s, uno cada {self.periodo:.1f} s '
            f'(primero en {self.retardo:.1f} s), en /cbf/obstaculos.')

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publicar(self):
        t = self.ahora() - self.t0
        z = self.cinta_z + self.lado_cubo / 2.0
        datos = []
        k = 0
        while t >= 0 and k * self.periodo <= t:
            y = self.y_entrada + self.velocidad * (t - k * self.periodo)
            if y <= self.y_fin:
                datos += [self.cinta_x, y, z, 0.0, self.velocidad, 0.0]
            k += 1
        self.pub.publish(Float64MultiArray(data=datos))


def main(args=None):
    rclpy.init(args=args)
    node = CubosVirtuales()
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
