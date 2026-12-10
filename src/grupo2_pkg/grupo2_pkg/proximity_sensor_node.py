#!/usr/bin/env python3
"""URM37 por el Arduino (lineas de texto en cm) -> sensor_msgs/Range.

Filtro de mediana por defecto (param mediana, impar; 1 = sin filtro): publica la mediana
de las ultimas `mediana` lecturas con el sello de tiempo de la lectura del MEDIO de la
ventana, asi el retardo del filtro no desplaza los tiempos que usan las rutinas.
Las lecturas sin filtrar salen en <topic>_crudo para depurar.

port:=auto (defecto) prueba /dev/ttyUSB* y luego /dev/ttyACM* y usa el primero que manda
lecturas: sirve igual el HC-SR04 (clon UNO, ttyUSB) que el URM37 (UNO R4, ttyACM).
"""
import glob
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range
import serial


class ProximitySerialNode(Node):
    def __init__(self):
        super().__init__('proximity_serial_node')

        self.declare_parameter('port', 'auto')  # auto: el primer ttyUSB*/ttyACM* que mande lecturas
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

        if port == 'auto':
            port = self.buscar_puerto(baud)
        self.ser = serial.Serial(port, baud, timeout=0)  # no bloqueante
        self.buffer = b''
        self.get_logger().info(f'Escuchando {port} @ {baud}; mediana de {n} lectura(s) en {topic}')

        self.create_timer(0.01, self.read_serial)  # 100 Hz

    def buscar_puerto(self, baud, espera=3.0):
        """Primer ttyUSB*/ttyACM* que manda una lectura numerica (el Arduino se reinicia al abrir)."""
        puertos = sorted(glob.glob('/dev/ttyUSB*')) + sorted(glob.glob('/dev/ttyACM*'))
        if not puertos:
            raise RuntimeError('No hay ningun /dev/ttyUSB* ni /dev/ttyACM*: conecta el sensor.')
        for p in puertos:
            try:
                with serial.Serial(p, baud, timeout=0.1) as ser:
                    t0 = time.monotonic()
                    while time.monotonic() - t0 < espera:
                        linea = ser.readline().strip()
                        try:
                            float(linea.decode())
                        except (ValueError, UnicodeDecodeError):
                            continue
                        self.get_logger().info(f'Sensor encontrado en {p} (puertos: {puertos}).')
                        return p
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f'{p}: no se pudo abrir ({e}).')
                continue
            self.get_logger().warn(f'{p}: sin lecturas en {espera:.0f} s.')
        self.get_logger().warn(f'Ningun puerto mando lecturas; uso el primero, {puertos[0]}.')
        return puertos[0]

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