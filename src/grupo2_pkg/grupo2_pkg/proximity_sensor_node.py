#!/usr/bin/env python3
"""URM37 por el Arduino (lineas de texto en cm) -> sensor_msgs/Range.

Filtro de mediana por defecto (param mediana, impar; 1 = sin filtro): publica la mediana
de las ultimas `mediana` lecturas con el sello de tiempo de la lectura del MEDIO de la
ventana, asi el retardo del filtro no desplaza los tiempos que usan las rutinas.
Las lecturas sin filtrar salen en <topic>_crudo para depurar.
"""
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range
import serial


class ProximitySerialNode(Node):
    def __init__(self):
        super().__init__('proximity_serial_node')

        self.declare_parameter('port', '/dev/ttyACM0')  # Arduino UNO R4 WiFi
        self.declare_parameter('baud', 115200)
        self.declare_parameter('topic', 'proximity')
        self.declare_parameter('frame_id', 'proximity_link')
        self.declare_parameter('min_range', 0.04)
        self.declare_parameter('max_range', 5.0)
        self.declare_parameter('mediana', 3)          # lecturas de la ventana (impar); 1 = sin filtro

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        self.frame_id = self.get_parameter('frame_id').value
        self.min_r = self.get_parameter('min_range').value
        self.max_r = self.get_parameter('max_range').value

        topic = self.get_parameter('topic').value
        self.pub = self.create_publisher(Range, topic, 10)
        self.pub_crudo = self.create_publisher(Range, f'{topic}_crudo', 10)
        n = int(self.get_parameter('mediana').value)
        if n < 1 or n % 2 == 0:
            raise ValueError(f'mediana debe ser impar y >= 1 (es {n})')
        self.ventana = deque(maxlen=n)

        self.ser = serial.Serial(port, baud, timeout=0)  # no bloqueante
        self.buffer = b''
        self.get_logger().info(f'Escuchando {port} @ {baud}; mediana de {n} lectura(s) en {topic}')

        self.create_timer(0.01, self.read_serial)  # 100 Hz

    def read_serial(self):
        try:
            self.buffer += self.ser.read(self.ser.in_waiting or 1)
        except serial.SerialException as e:
            self.get_logger().error(f'Error serial: {e}')
            return

        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            try:
                cm = float(line.decode().strip())
            except ValueError:
                continue  # línea corrupta
            if cm < 0:
                continue  # lectura inválida

            stamp = self.get_clock().now().to_msg()
            self.pub_crudo.publish(self.mensaje(stamp, cm / 100.0))
            self.ventana.append((stamp, cm / 100.0))
            if len(self.ventana) < self.ventana.maxlen:
                continue
            medio = self.ventana[len(self.ventana) // 2][0]
            valores = sorted(r for _, r in self.ventana)
            self.pub.publish(self.mensaje(medio, valores[len(valores) // 2]))

    def mensaje(self, stamp, rango):
        msg = Range()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.26  # 15 grados aprox
        msg.min_range = self.min_r
        msg.max_range = self.max_r
        msg.range = rango          # m
        return msg

    def destroy_node(self):
        if self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = ProximitySerialNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()