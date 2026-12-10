#!/usr/bin/env python3
"""Calibracion del sensor LATERAL (modo_sensor: lateral) de recoger_cubo y la piramide.

Lleva la pinza al punto de agarre, abierta, como en la rutina (la pinza puede estar
dentro del haz y cambiar lo que mide el sensor). Por la terminal:

  1. Enter con la cinta vacia delante del sensor  -> rango_reposo (o "sin eco")
  2. Enter con un cubo quieto en la cinta, dentro del haz -> rango_cubo (s = saltar)

La rutina cuenta "cubo en el haz" cuando la lectura baja del punto medio entre las dos
(sin rango_cubo: umbral_deteccion bajo el reposo). Guarda en archivo_reposo.

Usar calibrar_reposo_real.sh, con nero_base.launch.py corriendo. El brazo queda abajo.
"""

import os
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Range

from grupo2_pkg.interceptar_cubo import FIN, MEDIR, InterceptarCubo

T_MEDIDA = 1.0          # s
MAX_DESVIACION = 0.005  # m
MIN_SEPARACION = 0.02   # m entre reposo y cubo


class CalibrarReposo(InterceptarCubo):
    def __init__(self):
        super().__init__('calibrar_reposo', esperar_abajo=True)
        self.esperar_abajo = True
        self.lecturas = []
        self.create_subscription(Range, '/proximity', self.lectura_cb, 10)
        self.enter = threading.Event()
        self.texto = ''
        self.paso = None
        self.t_paso = None
        self.reposo = None

    def cargar_reposo(self):
        self.umbral_lateral = None   # aqui se mide

    def aplicar_calibracion(self):
        pass

    def cierre_cb(self):
        pass  # nunca cierra la pinza

    def lectura_cb(self, msg):
        ok = msg.min_range < msg.range < msg.max_range
        self.lecturas.append((time.monotonic(), msg.range if ok else None))
        if len(self.lecturas) > 400:
            del self.lecturas[:200]

    def pedir(self, texto, paso):
        self.paso = paso
        self.enter.clear()
        print(f'\n>>> {texto}', flush=True)

        def leer():
            try:
                linea = sys.stdin.readline()
                self.texto = linea.strip().lower() if linea else 'q'
            except Exception:
                self.texto = 'q'
            self.enter.set()
        threading.Thread(target=leer, daemon=True).start()

    def medir(self):
        ahora = time.monotonic()
        recientes = [r for t, r in self.lecturas if ahora - t <= T_MEDIDA]
        validas = np.array([r for r in recientes if r is not None])
        sin_eco = len(recientes) - len(validas)
        if len(validas) == 0:
            return None, None, 0, sin_eco
        return float(np.median(validas)), float(np.std(validas)), len(validas), sin_eco

    def guardar(self, cubo):
        ruta = os.path.expanduser(self.archivo_reposo)
        os.makedirs(os.path.dirname(ruta), exist_ok=True)
        datos = {
            'rango_reposo': None if self.reposo is None else round(self.reposo, 4),
            'rango_cubo': None if cubo is None else round(cubo, 4),
            'sensor_lateral_y': float(self.sensor_lateral_y),
            'objetivo_pinch': [float(v) for v in self.objetivo],
            'fecha': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        with open(ruta, 'w') as f:
            f.write('# calibrar_reposo: sensor lateral sin cubo (reposo) y con cubo en el haz (m)\n')
            yaml.safe_dump(datos, f, sort_keys=False)
        return ruta

    def esperar_enter(self):
        """True cuando hay Enter y ya paso T_MEDIDA desde el; 'q' termina."""
        if not self.enter.is_set():
            return False
        if self.texto == 'q':
            self.terminar('Calibracion cancelada: no se guardo nada.', aviso=True)
            return False
        if self.t_paso is None:
            if self.texto == 's':
                return True
            self.t_paso = time.monotonic()
            print(f'    midiendo {T_MEDIDA:.0f} s, no toques nada...', flush=True)
            return False
        if time.monotonic() - self.t_paso < T_MEDIDA:
            return False
        self.t_paso = None
        return True

    def rutina_cb(self):
        if self.fase == FIN:
            return
        if self.fase != MEDIR:
            super().rutina_cb()
            if self.fase == MEDIR:
                self.get_logger().info('Pinza abajo y abierta en el punto de agarre (como en la rutina).')
                self.pedir('Deja la cinta VACIA delante del sensor y pulsa Enter (mide el reposo).',
                           'reposo')
            return
        if not self.esperar_enter():
            return

        if self.paso == 'reposo':
            rango, desv, n, sin_eco = self.medir()
            if rango is not None and desv > MAX_DESVIACION:
                print(f'    NO VALIDA: reposo inestable (desv {1000 * desv:.1f} mm).')
                self.pedir('Revisa que nada se mueva delante del sensor y pulsa Enter.', 'reposo')
                return
            self.reposo = rango
            if rango is None:
                print(f'    reposo: sin eco ({sin_eco} lecturas). Cualquier eco contara como cubo.')
            else:
                print(f'    reposo: {rango:.3f} m (desv {1000 * desv:.1f} mm, {n} lecturas, {sin_eco} sin eco).')
            self.pedir('Pon un cubo QUIETO en la cinta, dentro del haz, y pulsa Enter '
                       '(s = saltar, q = salir).', 'cubo')
            return

        # paso == 'cubo'
        cubo = None
        if self.texto != 's':
            rango, desv, n, sin_eco = self.medir()
            problema = None
            if rango is None:
                problema = f'sin eco con el cubo ({sin_eco} lecturas): el haz no lo ve'
            elif desv > MAX_DESVIACION:
                problema = f'lecturas inestables (desv {1000 * desv:.1f} mm)'
            elif self.reposo is not None and self.reposo - rango < MIN_SEPARACION:
                problema = (f'cubo {rango:.3f} m casi igual al reposo {self.reposo:.3f} m: '
                            f'no se distinguen')
            if problema:
                print(f'    NO VALIDA: {problema}.')
                self.pedir('Recoloca el cubo en el haz y pulsa Enter (s = saltar, q = salir).', 'cubo')
                return
            cubo = rango
            print(f'    cubo: {rango:.3f} m (desv {1000 * desv:.1f} mm, {n} lecturas).')
        ruta = self.guardar(cubo)
        self.terminar(f'CALIBRADO el sensor lateral: reposo {self.reposo}, cubo {cubo}. Guardado en '
                      f'{ruta}. Quita el cubo, reinicia nero_base y lanza la rutina con modo_sensor lateral.')
        print('\n>>> Listo. Ctrl-C para salir. El brazo queda abajo con la pinza abierta.', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = CalibrarReposo()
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
