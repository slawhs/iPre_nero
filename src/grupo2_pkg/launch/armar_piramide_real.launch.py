"""armar_piramide_cinta en el brazo REAL, encima de nero_base.launch.py.

NO lanza driver, IK, sensor ni waypoint_manager: eso es la base, que va aparte y
tiene que estar corriendo antes (mismo ROS_DOMAIN_ID), con el brazo ya en su pose
inicial:

  ros2 launch grupo2_pkg nero_base.launch.py                 # terminal 1 (driver + IK + sensor + manager)
  ros2 launch grupo2_pkg armar_piramide_real.launch.py       # terminal 2
  ros2 topic pub --once /piramide/continuar std_msgs/msg/Empty '{}'   # terminal 3, cada ciclo

Este launch levanta solo:
  armar_piramide_cinta  config/armar_piramide_real.yaml (geometria del montaje real)
  ros2 bag record       opcional (record:=true), en bag_dir

La rutina espera /piramide/continuar antes de cada cubo (pausa_entre_cubos).
Los cubos se cargan a mano en la cinta, uno por ciclo, cuando lo pida.
Tener la parada de emergencia a mano.
Parada por software: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'

Ejemplos:
  ros2 launch grupo2_pkg armar_piramide_real.launch.py solo_movimientos:=true ultimo_cubo:=1  # ensayo en seco
  ros2 launch grupo2_pkg armar_piramide_real.launch.py ultimo_cubo:=1                         # un cubo
  ros2 launch grupo2_pkg armar_piramide_real.launch.py                                        # piramide completa
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROUTINE = 'armar_piramide_cinta'
ROUTINE_PARAMS = 'armar_piramide_real.yaml'
BAG_TOPICS = [
    '/control/move_j', '/control/joint_states', '/feedback/joint_states',
    '/feedback/arm_status', '/feedback/tcp_pose', '/feedback/gripper_status',
    '/ik/state', '/ik/desired_pose', '/commands/waypoints', '/commands/cancel_waypoint',
    '/commands/estop', '/proximity', '/rosout',
    '/piramide/continuar', '/piramide/cargar_cinta', '/piramide/cubo_en_cinta',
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

    # primer_cubo / ultimo_cubo / solo_movimientos: vacio = lo que diga el yaml
    overrides = {}
    for nombre in ('primer_cubo', 'ultimo_cubo'):
        if arg(nombre):
            overrides[nombre] = int(arg(nombre))
    if arg('solo_movimientos'):
        overrides['solo_movimientos'] = arg('solo_movimientos') == 'true'
    acciones.append(Node(package='grupo2_pkg', executable=ROUTINE, name='armar_piramide',
                         output='screen',
                         parameters=[os.path.join(config, ROUTINE_PARAMS), overrides]))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('record', default_value='true', choices=['true', 'false'],
                              description='Grabar un rosbag de la corrida'),
        DeclareLaunchArgument('bag_dir', default_value='~/nero_bags',
                              description='Carpeta donde se guardan los bags'),
        DeclareLaunchArgument('primer_cubo', default_value='',
                              description='Primer cubo de la secuencia (vacio = yaml)'),
        DeclareLaunchArgument('ultimo_cubo', default_value='',
                              description='Ultimo cubo de la secuencia (vacio = yaml)'),
        DeclareLaunchArgument('solo_movimientos', default_value='', choices=['', 'true', 'false'],
                              description='true = ensayo de trayectorias sin interceptar ni agarrar'),
        OpaqueFunction(function=nodos),
    ])
