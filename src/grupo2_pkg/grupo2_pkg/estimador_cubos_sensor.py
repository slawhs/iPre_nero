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
  - Con un_cubo y detectar_quietos (como armar_piramide_sensor) también se
    detectan cubos detenidos (|v| < v_min): se publican con v = 0. Los ecos de
    la pinza se descartan por posición (margen_brazo), no por velocidad.
  - Sin un_cubo, los ecos quietos no se publican: solo v entre v_min y v_max.
  - Un cubo que el sensor debería ver y no ve durante t_perdida se quita
    (p. ej. lo sacaron de la cinta a mano).

Tiempos con el reloj ROS del mensaje (header.stamp).
"""

import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64, Float64MultiArray


class Pista:
    """Un cubo seguido: muestras (t, y) y su último ajuste."""

    def __init__(self, t, y):
        self.muestras = deque([(t, y)])
        self.ajuste = None      # (y0, v, t0): y(t) = y0 + v (t - t0)
        self.t_ultima = t

        self.quieto = None      # último estado informado (para el log)
        self.discrepantes = []  # ecos seguidos lejos de la predicción

    def prediccion(self, t, v_min=0.0):
        if self.ajuste is None:
            return self.muestras[-1][1]
        y0, v, t0 = self.ajuste
        if abs(v) < v_min:
            v = 0.0             # cubo detenido: no se propaga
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
            'latencia_sensor': 0.0,  # s, antigüedad de cada lectura al llegar (se resta del sello)
            'n_discrepantes': 4,
            'mov_arranque': 0.005,   # m desde el punto de parada para contar que arrancó     # ecos seguidos lejos de la predicción para reubicar el cubo
            'detectar_quietos': True,  # con un_cubo: también cubos detenidos (v = 0)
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
        # Versión 2 (barrer_cinta): la pinza se mueve y publica su y en /cbf/y_brazo.
        # Mientras llegue, y_brazo es esa y el cubo se quita al salir de la cinta
        # (la pinza puede volver sobre él). Sin ese tópico: versión 1, pinza fija.
        self.y_brazo_movil = None
        self.t_y_brazo = -math.inf
        self.create_subscription(Float64, '/cbf/y_brazo', self.y_brazo_cb, 10)
        # y MEDIDA de la pinza (ik_nero_cbf). Si llega, manda sobre la comandada: con el
        # brazo atrasado (o levantado por la CBF) la comandada no dice dónde está la pinza,
        # y su eco se tomaba por un cubo detenido.
        self.y_pinza_medida = None
        self.t_pinza = -math.inf
        self.create_subscription(PointStamped, '/cbf/pinza', self.pinza_cb, 10)
        self.create_subscription(Range, '/proximity', self.medida_cb, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/cbf/obstaculos', 10)
        self.create_timer(1.0 / self.tasa, self.publicar)
        self.get_logger().info(
            f'Estimador de cubos: /proximity (sensor en y={self.sensor_y:.4f}) -> /cbf/obstaculos. '
            f'Supone cubos centrados en x={self.cinta_x:.3f} y apoyados en z={self.cinta_z:.3f}.')

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def y_brazo_cb(self, msg):
        if self.y_brazo_movil is None:
            self.get_logger().info('Llega /cbf/y_brazo: pinza movil (version 2).')
        self.y_brazo_movil = float(msg.data)
        self.t_y_brazo = self.ahora()

    def pinza_cb(self, msg):
        self.y_pinza_medida = float(msg.point.y)
        self.t_pinza = self.ahora()

    def brazo_movil(self):
        return self.ahora() - self.t_y_brazo < 0.5

    def y_pinza(self):
        if self.ahora() - self.t_pinza < 0.5:
            y = self.y_pinza_medida
            if self.brazo_movil():
                y = min(y, self.y_brazo_movil)  # la más cercana al sensor
            return y
        return self.y_brazo_movil if self.brazo_movil() else self.y_brazo

    # ------------------------------------------------------------ medidas
    def medida_cb(self, msg):
        if not (msg.min_range < msg.range < msg.max_range) or not math.isfinite(msg.range):
            return
        y = self.sensor_y + float(msg.range) + self.lado_cubo / 2.0
        if y > self.y_fin:
            return  # eco más allá de la cinta
        if self.un_cubo and y > self.y_pinza() - self.margen_brazo:
            return  # eco del brazo (o de algo tapado por él)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - self.latencia_sensor

        if self.un_cubo:
            activa = next((p for p in self.pistas if self.valida(p)), None)
            if activa is not None:
                # Solo hay un cubo en la cinta: todo eco visible (antes del brazo) es él.
                y_pred = activa.prediccion(t, self.v_min)
                if abs(y_pred - y) <= self.puerta:
                    activa.discrepantes.clear()
                    activa.muestras.append((t, y))
                    activa.t_ultima = t
                    while activa.muestras and t - activa.muestras[0][0] > self.ventana:
                        activa.muestras.popleft()
                    self.ajustar(activa)
                    return
                # El sensor ve el cubo lejos de la predicción (p. ej. se detuvo y la
                # predicción siguió de largo): con n_discrepantes ecos seguidos y
                # coherentes entre sí, se reubica ahí, detenido, hasta que el ajuste diga otra cosa.
                d = activa.discrepantes
                if d and abs(d[-1][1] - y) > self.puerta:
                    d.clear()
                d.append((t, y))
                if len(d) >= self.n_discrepantes:
                    y0 = float(np.median([m[1] for m in d]))
                    self.get_logger().warn(
                        f'El sensor ve el cubo en y={y0:.3f} m y la prediccion era y={y_pred:.3f} m: '
                        f'se reubica (detenido).')
                    activa.muestras = deque(d)
                    activa.ajuste = (y0, 0.0, t)
                    activa.t_ultima = t
                    activa.quieto = True
                    d.clear()
                return

        pista = min(self.pistas, key=lambda p: abs(p.prediccion(t, self.v_min) - y), default=None)
        if pista is None or abs(pista.prediccion(t, self.v_min) - y) > self.puerta:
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
        if pista.quieto and v >= self.v_min:
            # Arranca tras estar detenido (como t_arranque en interceptar_cubo): las
            # lecturas de cuando estaba quieto bajarían la velocidad. Se ajusta solo
            # con las que ya se alejaron del punto de parada.
            y_parada = pista.ajuste[0]
            movidas = y > y_parada + self.mov_arranque
            if movidas.sum() < self.min_muestras:
                return  # aún no hay suficientes: sigue detenido
            primera = int(np.argmax(movidas))
            pista.muestras = deque(pista.muestras)
            for _ in range(max(primera - 1, 0)):
                pista.muestras.popleft()          # deja una lectura de la parada como ancla
            t, y = t[max(primera - 1, 0):], y[max(primera - 1, 0):]
            v, y0 = np.polyfit(t - t[-1], y, 1)
        valida_antes = self.valida(pista)
        pista.ajuste = (float(y0), float(v), float(t[-1]))
        if not self.valida(pista):
            return
        quieto = self.velocidad(pista) == 0.0
        if not valida_antes:
            estado = 'detenido' if quieto else f'v={v:.3f} m/s'
            self.get_logger().info(f'Cubo detectado: y={y0:.3f} m, {estado}')
            if self.un_cubo:
                self.pistas = [pista]  # descarta los demás candidatos
        elif quieto != pista.quieto:
            self.get_logger().info(f'Cubo {"se detuvo" if quieto else f"en marcha, v={v:.3f} m/s"} '
                                   f'en y={y0:.3f} m')
        pista.quieto = quieto

    def quietos_validos(self):
        return self.un_cubo and self.detectar_quietos

    def velocidad(self, pista):
        v = pista.ajuste[1]
        return 0.0 if abs(v) < self.v_min else v

    def valida(self, pista):
        if pista.ajuste is None:
            return False
        v = pista.ajuste[1]
        return self.v_min <= v <= self.v_max or (self.quietos_validos() and abs(v) < self.v_min)

    # --------------------------------------------------------- publicación
    def publicar(self):
        t = self.ahora()
        vivas = []
        for p in self.pistas:
            if self.valida(p):
                fijo = self.un_cubo and not self.brazo_movil()
                y_sale = self.y_brazo + self.margen_brazo if fijo else self.y_fin + self.lado_cubo
                if p.prediccion(t, self.v_min) > y_sale:
                    self.get_logger().info('Cubo paso el brazo: se quita' if fijo else 'Cubo salio de la cinta')
                    continue  # ya salió de la cinta
                visible = p.prediccion(t, self.v_min) < self.y_pinza() - self.margen_brazo
                if self.un_cubo and visible and t - p.t_ultima > self.t_perdida:
                    self.get_logger().info('El sensor ya no ve el cubo: se quita')
                    continue
            elif t - p.t_ultima > self.t_perdida:
                continue      # eco que nunca se movió como un cubo
            vivas.append(p)
        self.pistas = vivas

        z = self.cinta_z + self.lado_cubo / 2.0
        msg = Float64MultiArray()
        msg.data = [float(x) for p in vivas if self.valida(p)
                    for x in (self.cinta_x, p.prediccion(t, self.v_min), z, 0.0, self.velocidad(p), 0.0)]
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
