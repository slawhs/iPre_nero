"""armar_piramide_cinta en el brazo REAL, encima de nero_can_ctrl.

NO lanza el driver: nero_can_ctrl va aparte y tiene que estar corriendo antes
(mismo ROS_DOMAIN_ID), con el brazo ya en su pose inicial:

  ros2 launch nero_ctrl nero_can_ctrl.launch.py mode:=real      # terminal 1, aparte
  ros2 launch grupo2_pkg armar_piramide_real.launch.py          # terminal 2
  ros2 topic pub --once /piramide/continuar std_msgs/msg/Empty '{}'   # terminal 3, cada ciclo

Este launch levanta solo lo que va encima del driver:
  ik_nero            config/ik_nero.yaml (mismos parametros que en simulacion)
  waypoint_manager   /commands/waypoints -> /ik/desired_pose
  proximity_sensor   Arduino por USB -> /proximity
  armar_piramide_cinta  config/armar_piramide_real.yaml (geometria del montaje real)
  ros2 bag record    opcional (record:=true), en bag_dir

La rutina espera /piramide/continuar antes de cada cubo (pausa_entre_cubos).
Los cubos se cargan a mano en la cinta, uno por ciclo, cuando lo pida.
Tener la parada de emergencia a mano.
Parada por software: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'

Ejemplos:
  ros2 launch grupo2_pkg armar_piramide_real.launch.py solo_movimientos:=true ultimo_cubo:=1  # ensayo en seco
  ros2 launch grupo2_pkg armar_piramide_real.launch.py ultimo_cubo:=1                         # un cubo
  ros2 launch grupo2_pkg armar_piramide_real.launch.py                                        # piramide completa
  ros2 launch grupo2_pkg armar_piramide_real.launch.py max_step_joint:=0.02   # sobrescribe ik_nero.yaml
"""

import os
import time
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROUTINE = 'armar_piramide_cinta'
ROUTINE_PARAMS = 'armar_piramide_real.yaml'
IK_MODEL = 'scene_nero_arm.xml'   # solo el brazo: misma cinematica que el real
CARPETA_MODELO = os.path.join('mujoco', 'agilex_arm', 'agilex_nero')
BAG_TOPICS = [
    '/control/move_j', '/control/joint_states', '/feedback/joint_states',
    '/feedback/arm_status', '/feedback/tcp_pose', '/feedback/gripper_status',
    '/ik/state', '/ik/desired_pose', '/commands/waypoints', '/commands/cancel_waypoint',
    '/commands/estop', '/proximity', '/rosout',
    '/piramide/continuar', '/piramide/cargar_cinta', '/piramide/cubo_en_cinta',
]


def ruta_modelo_ik():
    """Ruta absoluta de scene_nero_arm.xml (misma busqueda que simulacion_cubo.launch.py)."""
    carpetas = []
    if os.environ.get('NERO_MUJOCO_DIR'):
        carpetas.append(os.path.expanduser(os.environ['NERO_MUJOCO_DIR']))
    try:
        carpetas.append(os.path.join(get_package_share_directory('agx_arm_description'), CARPETA_MODELO))
    except PackageNotFoundError:
        pass
    for carpeta in Path(__file__).resolve().parents:
        carpetas.append(str(carpeta / CARPETA_MODELO))
        carpetas.append(str(carpeta / 'src' / CARPETA_MODELO))
    for carpeta in carpetas:
        ruta = os.path.join(carpeta, IK_MODEL)
        if os.path.isfile(ruta):
            return ruta
    raise FileNotFoundError(f"No se encontro {IK_MODEL}. Define NERO_MUJOCO_DIR. Probadas:\n  "
                            + "\n  ".join(carpetas))


def nodos(context, *args, **kwargs):
    def arg(nombre):
        return LaunchConfiguration(nombre).perform(context)

    config = os.path.join(get_package_share_directory('grupo2_pkg'), 'config')

    # ik_nero: config/ik_nero.yaml + overrides opcionales (vacio = usar el yaml)
    ik_override = {'robot_path': ruta_modelo_ik()}
    for nombre in ('alpha', 'max_step_joint'):
        if arg(nombre):
            ik_override[nombre] = float(arg(nombre))

    acciones = [
        LogInfo(msg=f'[{ROUTINE}_real] Sin driver: nero_can_ctrl mode:=real debe estar corriendo aparte.'),
        Node(package='grupo2_pkg', executable='ik_nero', output='screen',
             parameters=[os.path.join(config, 'ik_nero.yaml'), ik_override]),
        Node(package='grupo2_pkg', executable='waypoint_manager', output='screen'),
    ]

    if arg('sensor') == 'true':
        acciones.append(Node(package='grupo2_pkg', executable='proximity_sensor_node', output='screen',
                             parameters=[{'port': arg('sensor_port')}]))

    if arg('record') == 'true':
        os.makedirs(os.path.expanduser(arg('bag_dir')), exist_ok=True)
        bag = os.path.join(os.path.expanduser(arg('bag_dir')),
                           f"{ROUTINE}_real_{time.strftime('%Y%m%d_%H%M%S')}")
        acciones.append(LogInfo(msg=f'[{ROUTINE}_real] Grabando bag en {bag}'))
        acciones.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag, *BAG_TOPICS],
                                       output='screen'))

    # La rutina al final: deja que ik_nero y waypoint_manager se conecten al driver primero.
    # primer_cubo / ultimo_cubo / solo_movimientos: vacio = lo que diga el yaml
    overrides = {}
    for nombre in ('primer_cubo', 'ultimo_cubo'):
        if arg(nombre):
            overrides[nombre] = int(arg(nombre))
    if arg('solo_movimientos'):
        overrides['solo_movimientos'] = arg('solo_movimientos') == 'true'
    rutina = Node(package='grupo2_pkg', executable=ROUTINE, name='armar_piramide', output='screen',
                  parameters=[os.path.join(config, ROUTINE_PARAMS), overrides])
    acciones.append(TimerAction(period=float(arg('routine_delay')), actions=[rutina]))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sensor', default_value='true', choices=['true', 'false'],
                              description='Lanzar proximity_sensor_node (Arduino por USB)'),
        DeclareLaunchArgument('sensor_port', default_value='/dev/ttyACM0',
                              description='Puerto serie del Arduino del sensor'),
        DeclareLaunchArgument('record', default_value='true', choices=['true', 'false'],
                              description='Grabar un rosbag de la corrida'),
        DeclareLaunchArgument('bag_dir', default_value='~/nero_bags',
                              description='Carpeta donde se guardan los bags'),
        DeclareLaunchArgument('alpha', default_value='',
                              description='ik_nero: sobrescribe alpha de ik_nero.yaml (vacio = yaml)'),
        DeclareLaunchArgument('max_step_joint', default_value='',
                              description='ik_nero: sobrescribe max_step_joint de ik_nero.yaml (vacio = yaml)'),
        DeclareLaunchArgument('routine_delay', default_value='3.0',
                              description='Segundos antes de arrancar la rutina'),
        DeclareLaunchArgument('primer_cubo', default_value='',
                              description='Primer cubo de la secuencia (vacio = yaml)'),
        DeclareLaunchArgument('ultimo_cubo', default_value='',
                              description='Ultimo cubo de la secuencia (vacio = yaml)'),
        DeclareLaunchArgument('solo_movimientos', default_value='', choices=['', 'true', 'false'],
                              description='true = ensayo de trayectorias sin interceptar ni agarrar'),
        OpaqueFunction(function=nodos),
    ])
