"""Simulacion de armar_piramide_sensor con la geometria del montaje REAL y 6 cubos.

Como simulacion_piramide_cinta.launch.py (nunca lanza el backend CAN real), pero con
scene_nero_piramide_cinta_real.xml: cinta en x = -0.34 con la banda a 7 cm, sensor
en y = -0.339 y la piramide del lado del brazo. La rutina usa los MISMOS yaml que en
el brazo real (recoger_cubo_real.yaml + armar_piramide_sensor_real.yaml) y pide cada
cubo a la cinta simulada (simular_cinta:=true). Cambios solo de simulacion:
  - sin archivo de calibracion: sensor_y = -0.339 es exacto en la escena
  - medio_cubo 0.025 (cubos de 5 cm)
  - latencia_cierre 0.12 s (orden por la cola de waypoint_manager -> dedos en el cubo: ~118 ms medido)

Ejemplos:
  ros2 launch grupo2_pkg simulacion_piramide_sensor.launch.py
  ros2 launch grupo2_pkg simulacion_piramide_sensor.launch.py cube_speed:=0.25
  ros2 launch grupo2_pkg simulacion_piramide_sensor.launch.py modo_sensor:=lateral
"""
from pathlib import Path
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Geometria de la cinta en scene_nero_piramide_cinta_real.xml / cinta_montaje_real.xml
CINTA = ['--cinta-x', '-0.34', '--cinta-z', '0.070', '--y-fin', '0.42']


def workspace():
    for p in Path(__file__).resolve().parents:
        if (p / 'src/agx_arm_description/scripts/mujoco_piramide_cinta.py').is_file():
            return p
    raise FileNotFoundError('No se encontro el workspace fuente de la piramide.')


def nodos(context, *args, **kwargs):
    root = workspace()
    model = Path(os.environ.get('NERO_MUJOCO_DIR', str(root / 'src/mujoco/agilex_arm/agilex_nero')))
    scene = model / 'scene_nero_piramide_cinta_real.xml'
    script = root / 'src/agx_arm_description/scripts/mujoco_piramide_cinta.py'
    config = os.path.join(get_package_share_directory('grupo2_pkg'), 'config')

    lateral = LaunchConfiguration('modo_sensor').perform(context) == 'lateral'
    sitio = ['--proximity-site', 'proximity_lateral_site'] if lateral else []
    viewer = ExecuteProcess(cmd=['python3', str(script), str(scene), '--cube-speed',
                                 LaunchConfiguration('cube_speed').perform(context), *CINTA,
                                 '--y-entrada', LaunchConfiguration('y_entrada').perform(context), *sitio,
                                 *(['--ruido', r] if (r := LaunchConfiguration('ruido').perform(context)) else [])],
                            output='screen')
    extra = {}
    if lateral:
        # Reposo y cubo del sensor lateral simulado (rayo central): sin eco en reposo y el cubo
        # a 0.42 - 0.34 - 0.025 = 0.055 m. Equivale a correr calibrar_reposo en la escena.
        ruta = os.path.join(tempfile.gettempdir(), 'grupo2_sim_calibracion_sensor_lateral.yaml')
        with open(ruta, 'w') as f:
            f.write('rango_reposo: null\nrango_cubo: 0.055\nsensor_lateral_y: 0.175\n'
                    'objetivo_pinch: [-0.34, 0.275, 0.115]\nfecha: sim\n')
        extra = {'modo_sensor': 'lateral', 'archivo_reposo': ruta, 'sensor_lateral_y': 0.175,
                 'largo_efectivo': 0.05}
    main = Node(package='nero_ctrl', executable='main_node', name='main_node', output='screen')
    can = Node(package='nero_ctrl', executable='can_module', name='can_module', output='screen')
    ik = Node(package='grupo2_pkg', executable='ik_nero', output='screen',
              parameters=[os.path.join(config, 'ik_nero.yaml'),
                          {'robot_path': str(model / 'scene_nero_arm.xml')}])
    manager = Node(package='grupo2_pkg', executable='waypoint_manager', output='screen')
    rutina = Node(package='grupo2_pkg', executable='armar_piramide_sensor', output='screen',
                  parameters=[os.path.join(config, 'recoger_cubo_real.yaml'),
                              os.path.join(config, 'armar_piramide_sensor_real.yaml'),
                              {'simular_cinta': True, 'usar_calibracion': False,
                               'sensor_y': -0.339, 'medio_cubo': 0.025, 'latencia_cierre': 0.12,
                               **extra}])
    start = ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                                '/start_running_nodes', 'std_msgs/msg/Bool', '{data: true}'],
                           output='screen')
    started = False

    def after_home(event):
        nonlocal started
        if not started and 'Published initial joint states (attempt 3/3)' in event.text.decode(errors='ignore'):
            started = True
            return [ik, manager, rutina]
        return None

    return [
        RegisterEventHandler(OnProcessIO(target_action=can, on_stdout=after_home, on_stderr=after_home)),
        RegisterEventHandler(OnProcessExit(target_action=viewer,
                                           on_exit=[EmitEvent(event=Shutdown(reason='Visor cerrado'))])),
        viewer,
        TimerAction(period=2.0, actions=[main, can, start]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ruido', default_value='',
                              description="ruido del sensor simulado: '' (ninguno), real (URM37 medido) o alto"),
        DeclareLaunchArgument('y_entrada', default_value='-0.26',
                              description='y donde aparece el cubo en la cinta (m)'),
        DeclareLaunchArgument('cube_speed', default_value='0.08',
                              description='Velocidad de la cinta simulada (m/s, hasta 0.6)'),
        DeclareLaunchArgument('modo_sensor', default_value='linea', choices=['linea', 'lateral'],
                              description="Sensor simulado: 'linea' (inicio de la cinta) o 'lateral'"),
        OpaqueFunction(function=nodos),
    ])
