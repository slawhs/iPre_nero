#!/usr/bin/env python3
"""Calibracion del punto de agarre de recoger_cubo con el sensor de proximidad.

Lleva la pinza al punto de agarre (sobrevuelo y bajada, como recoger_cubo con
esperar_abajo) y la deja ahi ABIERTA. Por la terminal:

  Enter con el cubo puesto a mano entre los dedos, donde se quiere agarrar.

La pinza sube altura_medida (sin tocar el cubo) y se mide la distancia del sensor al
cubo (mediana de ~1 s). Se mide con la pinza arriba porque, abajo, los dedos abiertos
tambien devuelven eco a casi la misma distancia que el cubo (en sim, 0.590 m los dos)
y no se distinguen.

Guarda la lectura en archivo_calibracion. recoger_cubo (usar_calibracion: true) la
usa como punto de llegada: el cierre se ordena latencia_cierre s antes de que el
cubo, a la velocidad que lleve, llegue a esa lectura.

No va con ros2 launch (necesita la terminal): usar calibrar_agarre_real.sh, con
nero_base.launch.py corriendo. El brazo se queda arriba al terminar: reiniciar la
base lo devuelve a la pose inicial.

  ros2 run grupo2_pkg calibrar_agarre --ros-args --params-file config/recoger_cubo_real.yaml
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

T_MEDIDA = 1.0          # s de lecturas por medida
MIN_LECTURAS = 10
MAX_DESVIACION = 0.005  # m
T_ASENTAR = 0.5         # s quieto arriba antes de medir


class CalibrarAgarre(InterceptarCubo):
    def __init__(self):
        super().__init__('calibrar_agarre', esperar_abajo=True)
        self.esperar_abajo = True       # la calibracion siempre es con la pinza abajo
        self.lecturas = []              # (t, rango); None = sin eco
        self.create_subscription(Range, '/proximity', self.lectura_cb, 10)
        self.enter = threading.Event()
        self.texto = ''
        self.paso = None
        self.t_enter = None
        self.altura_medida = self.declare_parameter('altura_medida', 0.10).value
        self.pose_medida = self.objetivo + np.array([0.0, 0.0, self.altura_medida])

    def aplicar_calibracion(self):
        pass  # aqui se mide, no se usa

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
                self.texto = linea.strip().lower() if linea else 'q'   # EOF = salir
            except Exception:
                self.texto = 'q'
            self.enter.set()
        threading.Thread(target=leer, daemon=True).start()

    def medir(self):
        """Mediana de las lecturas de los ultimos T_MEDIDA s: (mediana, desviacion, n, sin_eco)."""
        ahora = time.monotonic()
        recientes = [r for t, r in self.lecturas if ahora - t <= T_MEDIDA]
        validas = np.array([r for r in recientes if r is not None])
        sin_eco = len(recientes) - len(validas)
        if len(validas) == 0:
            return None, None, 0, sin_eco
        return float(np.median(validas)), float(np.std(validas)), len(validas), sin_eco

    def guardar(self, rango, desviacion, n):
        ruta = os.path.expanduser(self.archivo_calibracion)
        os.makedirs(os.path.dirname(ruta), exist_ok=True)
        datos = {
            'rango_agarre': round(rango, 4),
            'desviacion': round(desviacion, 4),
            'lecturas': n,
            'altura_medida': float(self.altura_medida),
            'objetivo_pinch': [float(v) for v in self.objetivo],
            'fecha': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        with open(ruta, 'w') as f:
            f.write('# calibrar_agarre: lectura del sensor con el cubo entre los dedos (m)\n')
            yaml.safe_dump(datos, f, sort_keys=False)
        return ruta

    def rutina_cb(self):
        if self.fase == FIN:
            return
        if self.fase != MEDIR:
            super().rutina_cb()   # ESPERA -> sobrevuelo -> bajada con la pinza abierta
            if self.fase == MEDIR:
                self.get_logger().info('Pinza abajo y abierta en el punto de agarre.')
                self.pedir('Pon el cubo ENTRE LOS DEDOS, centrado donde quieres agarrarlo, y pulsa '
                           f'Enter: la pinza sube {100 * self.altura_medida:.0f} cm y mide '
                           '(q = salir).', 'colocar')
            return

        if self.paso == 'colocar':
            if not self.enter.is_set():
                return
            if self.texto == 'q':
                self.terminar('Calibracion cancelada: no se guardo nada.', aviso=True)
                return
            self.enviar_pose(self.pose_medida)
            print(f'    subiendo a {np.round(self.pose_medida, 3).tolist()} (no muevas el cubo)...',
                  flush=True)
            self.paso = 'subir'
            self.t_paso = time.monotonic()
            return

        if self.paso == 'subir':
            if not self.cerca_de(self.pose_medida):
                if time.monotonic() - self.t_paso > self.timeout:
                    self.terminar('La pinza no llego arriba (IK rechazada?).', aviso=True)
                return
            self.paso = 'medir'
            self.t_paso = time.monotonic()
            print(f'    arriba. Midiendo {T_MEDIDA:.0f} s, no toques nada...', flush=True)
            return

        if self.paso == 'medir':
            if time.monotonic() - self.t_paso < T_ASENTAR + T_MEDIDA:
                return
            rango, desv, n, sin_eco = self.medir()
            problema = None
            if rango is None or n < MIN_LECTURAS:
                problema = f'solo {n} lecturas validas ({sin_eco} sin eco)'
            elif desv > MAX_DESVIACION:
                problema = (f'lecturas inestables (desv {1000 * desv:.1f} mm > '
                            f'{1000 * MAX_DESVIACION:.0f} mm)')
            if problema:
                print(f'    NO VALIDA: {problema}.')
                self.pedir('Revisa el cubo y pulsa Enter para medir otra vez (q = salir).', 'repetir')
                return
            ruta = self.guardar(rango, desv, n)
            sensor_y = self.y_int - rango - self.medio_cubo
            self.terminar(
                f'CALIBRADO: cubo en el punto de agarre a {rango:.3f} m del sensor (desv '
                f'{1000 * desv:.1f} mm, {n} lecturas). Guardado en {ruta}. Equivale a sensor_y = '
                f'{sensor_y:.3f} (yaml {self.sensor_y:.3f}). Reinicia nero_base y lanza '
                f'recoger_cubo_real.')
            print('\n>>> Listo. Ctrl-C para salir. El brazo queda arriba con la pinza abierta.',
                  flush=True)
            return

        if self.paso == 'repetir' and self.enter.is_set():
            if self.texto == 'q':
                self.terminar('Calibracion cancelada: no se guardo nada.', aviso=True)
                return
            self.paso = 'medir'
            self.t_paso = time.monotonic()
            print(f'    midiendo {T_MEDIDA:.0f} s, no toques nada...', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = CalibrarAgarre()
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
