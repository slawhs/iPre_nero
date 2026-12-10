"""armar_piramide_sensor en el brazo REAL, encima de nero_base.launch.py.

Recoge los cubos de la cinta uno a uno con el sensor de proximidad (como
recoger_cubo_real) y arma una piramide 3-2-1 del lado del brazo, en y > 0.

NO lanza driver, IK, sensor ni waypoint_manager. Flujo:

  ros2 launch grupo2_pkg nero_base.launch.py                  # T1
  bash ./calibrar_agarre_real.sh                              # T2, una vez por montaje (Ctrl-C al final)
  (T1: Ctrl-C y relanzar nero_base: vuelve a la pose inicial)
  ros2 launch grupo2_pkg armar_piramide_sensor_real.launch.py # T2

Parametros: config/recoger_cubo_real.yaml (agarre en la cinta) y luego
config/armar_piramide_sensor_real.yaml (piramide).
Con cada "CUBO n/6: pon el cubo en la cinta" en el log, poner el siguiente cubo.

OJO: empieza a moverse en cuanto arranca. Parada de emergencia a mano.
Parada por software: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'

Ejemplos:
  ros2 launch grupo2_pkg armar_piramide_sensor_real.launch.py
  ros2 launch grupo2_pkg armar_piramide_sensor_real.launch.py record:=false
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROUTINE = "armar_piramide_sensor"
ROUTINE_PARAMS = ['recoger_cubo_real.yaml', 'armar_piramide_sensor_real.yaml']
BAG_TOPICS = [
    '/control/move_j', '/control/joint_states', '/feedback/joint_states',
    '/feedback/arm_status', '/feedback/tcp_pose', '/feedback/gripper_status',
    '/ik/state', '/ik/desired_pose', '/commands/waypoints', '/commands/cancel_waypoint',
    '/commands/estop', '/proximity', '/rosout',
]


def nodos(context, *args, **kwargs):
    def arg(nombre):
        return LaunchConfiguration(nombre).perform(context)

    config = os.path.join(get_package_share_directory('grupo2_pkg'), 'config')
    acciones = [LogInfo(msg=f'[{ROUTINE}_real] Va encima de nero_base.launch.py (debe estar corriendo).')]

    if arg('record') == 'true':
        os.makedirs(os.path.expanduser(arg('bag_dir')), exist_ok=True)
        bag = os.path.join(os.path.expanduser(arg('bag_dir')),
                           f"{ROUTINE}_real_{time.strftime('%Y%m%d_%H%M%S')}")
        acciones.append(LogInfo(msg=f'[{ROUTINE}_real] Grabando bag en {bag}'))
        acciones.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag, *BAG_TOPICS],
                                       output='screen'))

    # modo_sensor:= sobrescribe el del yaml (vacio = el del yaml)
    extra = [{'modo_sensor': arg('modo_sensor')}] if arg('modo_sensor') else []
    # ajuste_t/ajuste_k/ajuste_dist:= activan ajuste_velocidad con ese valor (vacio = el del yaml)
    ajuste = {k: float(arg(k)) for k in ('ajuste_t', 'ajuste_k', 'ajuste_dist') if arg(k)}
    # latencia_cierre/t_velocidades:= sobrescriben el yaml (vacio = el del yaml)
    extra += [{k: float(arg(k))} for k in ('latencia_cierre', 't_velocidades', 'altura_soltado',
                                           'apertura_cerrada', 't_ignorar_inicio') if arg(k)]
    if arg('altura_soltado'):
        acciones.append(LogInfo(msg=f"[{ROUTINE}_real] Soltado {1000 * float(arg('altura_soltado')):+.0f} mm "
                                    f"sobre la altura calculada."))
    if arg('ignorar_inicio'):
        extra.append({'ignorar_inicio': arg('ignorar_inicio') == 'true'})
    if ajuste:
        extra.append({'ajuste_velocidad': True, **ajuste})
        acciones.append(LogInfo(msg=f'[{ROUTINE}_real] Ajuste del cierre por velocidad: {ajuste}'))
    acciones.append(Node(package='grupo2_pkg', executable=ROUTINE, output='screen',
                         parameters=[*(os.path.join(config, f) for f in ROUTINE_PARAMS), *extra]))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('record', default_value='true', choices=['true', 'false'],
                              description='Grabar un rosbag de la corrida'),
        DeclareLaunchArgument('bag_dir', default_value='~/nero_bags',
                              description='Carpeta donde se guardan los bags'),
        DeclareLaunchArgument('modo_sensor', default_value='', choices=['', 'linea', 'lateral'],
                              description="Sensor: 'linea' (al inicio de la cinta) o 'lateral' "
                                          "(al costado, antes del agarre). Vacio = el del yaml"),
        DeclareLaunchArgument('ignorar_inicio', default_value='', choices=['', 'true', 'false'],
                              description='true: ignora las primeras lecturas al poner el cubo (vacio = yaml)'),
        DeclareLaunchArgument('t_ignorar_inicio', default_value='',
                              description='s de lecturas ignoradas con ignorar_inicio (vacio = yaml, 0.5)'),
        DeclareLaunchArgument('apertura_cerrada', default_value='',
                              description='m, hasta donde cierra la pinza (vacio = yaml, 0.035)'),
        DeclareLaunchArgument('latencia_cierre', default_value='',
                              description='s, orden de cierre -> dedos en el cubo (vacio = yaml)'),
        DeclareLaunchArgument('t_velocidades', default_value='',
                              description='s de lecturas para promediar las 3 velocidades (vacio = yaml)'),
        DeclareLaunchArgument('altura_soltado', default_value='',
                              description='m sumados a la z de soltado de todos los cubos '
                                          '(positivo = suelta mas arriba; vacio = yaml)'),
        DeclareLaunchArgument('ajuste_t', default_value='',
                              description='s fijos sumados a la llegada (activa ajuste_velocidad; vacio = yaml)'),
        DeclareLaunchArgument('ajuste_k', default_value='',
                              description='s por m/s sumados a la llegada (activa ajuste_velocidad; vacio = yaml)'),
        DeclareLaunchArgument('ajuste_dist', default_value='',
                              description='m de error fijo: suma ajuste_dist / v s (activa ajuste_velocidad; vacio = yaml)'),
        OpaqueFunction(function=nodos),
    ])
