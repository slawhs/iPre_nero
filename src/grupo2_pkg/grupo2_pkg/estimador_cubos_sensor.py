#!/usr/bin/env python3
"""Estima los cubos de la cinta a partir del sensor de proximidad y los publica para la CBF.

  escucha  /proximity       sensor_msgs/Range  (sensor en un extremo de la cinta, mirando a lo largo de ella)
  publica  /cbf/obstaculos  std_msgs/Float64MultiArray  [x, y, z, vx, vy, vz] por cubo (base_link)

El sensor solo mide la distancia a lo largo de la cinta (Y) hasta el cubo más
cercano. Por eso:
  - X y Z no se miden: se supone el cubo centrado en la cinta y apoyado en ella.
  - La velocidad sale del mismo ajuste lineal de InterceptarCubo.ajustar
    (ventana de muestras, descarte de atípicos).
  - Cuando entra un cubo nuevo entre el sensor y el anterior, el anterior deja
    de verse: se sigue publicando con su última velocidad (cinta a velocidad
    constante) hasta que sale de la cinta.
  - Ecos quietos (p. ej. la pinza cruzando el haz) no se publican: un cubo
    solo se publica con velocidad entre v_min y v_max.

Tiempos con el reloj ROS del mensaje (header.stamp).
"""

import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float64MultiArray


class Pista:
    """Un cubo seguido: muestras (t, y) y su último ajuste."""

    def __init__(self, t, y):
        self.muestras = deque([(t, y)])
        self.ajuste = None      # (y0, v, t0): y(t) = y0 + v (t - t0)
        self.t_ultima = t

    def prediccion(self, t):
        if self.ajuste is None:
            return self.muestras[-1][1]
        y0, v, t0 = self.ajuste
        return y0 + v * (t - t0)


class EstimadorCubosSensor(Node):
    def __init__(self):
        super().__init__('estimador_cubos_sensor')
        p = {
            'sensor_y': -0.4885,     # m, posición del sensor (scene_nero_cbf_cinta.xml)
            'cinta_x': -0.34,        # m, eje de la cinta
            'cinta_z': 0.064,        # m, superficie de la banda
            'lado_cubo': 0.05,       # m
            'y_fin': 0.347,          # m, donde el cubo sale de la banda plana
            'ventana': 1.0,          # s de muestras para el ajuste
            'min_muestras': 4,
            'min_duracion': 0.3,     # s entre la primera y la última muestra del ajuste
            'v_min': 0.01,           # m/s
            'v_max': 0.25,           # m/s
            'atipico': 0.03,         # m, residuo para descartar una muestra
            'puerta': 0.04,          # m, distancia máxima a la predicción para asociar una medida
            't_perdida': 1.5,        # s sin medidas para descartar una pista que nunca fue válida
            'tasa': 50.0,            # Hz de /cbf/obstaculos
            'un_cubo': True,         # solo 1 cubo a la vez: hasta que sale, no se detecta otro
            'y_brazo': 0.0,          # m, y de la pinza sobre la cinta
            'margen_brazo': 0.12,    # m: el cubo solo se corrige con medidas hasta y_brazo - margen;
                                     #    se quita al pasar y_brazo + margen (ya pasó la CBF)
        }
        for k, v in p.items():
            setattr(self, k, self.declare_parameter(k, v).value)
        if not self.v_min < self.v_max or self.min_muestras < 2 or self.tasa <= 0:
            raise ValueError('Parametros del estimador invalidos')

        self.pistas = []
        self.create_subscription(Range, '/proximity', self.medida_cb, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/cbf/obstaculos', 10)
        self.create_timer(1.0 / self.tasa, self.publicar)
        self.get_logger().info(
            f'Estimador de cubos: /proximity (sensor en y={self.sensor_y:.4f}) -> /cbf/obstaculos. '
            f'Supone cubos centrados en x={self.cinta_x:.3f} y apoyados en z={self.cinta_z:.3f}.')

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ medidas
    def medida_cb(self, msg):
        if not (msg.min_range < msg.range < msg.max_range) or not math.isfinite(msg.range):
            return
        y = self.sensor_y + float(msg.range) + self.lado_cubo / 2.0
        if y > self.y_fin:
            return  # eco más allá de la cinta
        if self.un_cubo and y > self.y_brazo - self.margen_brazo:
            return  # eco del brazo (o de algo tapado por él)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.un_cubo:
            activa = next((p for p in self.pistas if self.valida(p)), None)
            if activa is not None:
                # Ya hay un cubo en la cinta: solo se refina ese, el resto se ignora.
                # Cerca del brazo el sensor ve la pinza: desde ahí solo se propaga.
                y_pred = activa.prediccion(t)
                if y_pred < self.y_brazo - self.margen_brazo and abs(y_pred - y) <= self.puerta:
                    activa.muestras.append((t, y))
                    activa.t_ultima = t
                    while activa.muestras and t - activa.muestras[0][0] > self.ventana:
                        activa.muestras.popleft()
                    self.ajustar(activa)
                return

        pista = min(self.pistas, key=lambda p: abs(p.prediccion(t) - y), default=None)
        if pista is None or abs(pista.prediccion(t) - y) > self.puerta:
            pista = Pista(t, y)
            self.pistas.append(pista)
            self.get_logger().info(f'Nuevo eco en y={y:.3f} m')
        else:
            pista.muestras.append((t, y))
            pista.t_ultima = t
            while pista.muestras and t - pista.muestras[0][0] > self.ventana:
                pista.muestras.popleft()
        self.ajustar(pista)

    def ajustar(self, pista):
        """Igual que InterceptarCubo.ajustar: recta y(t) con descarte de atípicos."""
        if len(pista.muestras) < self.min_muestras:
            return
        t, y = np.array(pista.muestras).T
        if t[-1] - t[0] < self.min_duracion:
            return
        v, y0 = np.polyfit(t - t[-1], y, 1)
        buenas = np.abs(y - (y0 + v * (t - t[-1]))) < self.atipico
        if buenas.sum() < self.min_muestras:
            return
        if not buenas.all():
            v, y0 = np.polyfit(t[buenas] - t[-1], y[buenas], 1)
        valida_antes = self.valida(pista)
        pista.ajuste = (float(y0), float(v), float(t[-1]))
        if self.valida(pista) and not valida_antes:
            self.get_logger().info(f'Cubo detectado: y={y0:.3f} m, v={v:.3f} m/s')
            if self.un_cubo:
                self.pistas = [pista]  # descarta los demás candidatos

    def valida(self, pista):
        return pista.ajuste is not None and self.v_min <= pista.ajuste[1] <= self.v_max

    # --------------------------------------------------------- publicación
    def publicar(self):
        t = self.ahora()
        vivas = []
        for p in self.pistas:
            if self.valida(p):
                y_sale = self.y_brazo + self.margen_brazo if self.un_cubo else self.y_fin + self.lado_cubo
                if p.prediccion(t) > y_sale:
                    self.get_logger().info('Cubo paso el brazo: se quita')
                    continue  # ya salió de la cinta
            elif t - p.t_ultima > self.t_perdida:
                continue      # eco que nunca se movió como un cubo
            vivas.append(p)
        self.pistas = vivas

        z = self.cinta_z + self.lado_cubo / 2.0
        msg = Float64MultiArray()
        msg.data = [float(x) for p in vivas if self.valida(p)
                    for x in (self.cinta_x, p.prediccion(t), z, 0.0, p.ajuste[1], 0.0)]
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EstimadorCubosSensor()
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
