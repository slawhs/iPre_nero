"""Base del Nero: driver + IK + sensor + ejecutor de waypoints. HARDWARE por defecto.

  nero_can_ctrl      mode:=real (defecto): agx_arm_ctrl por CAN (can0) + main_node + can_module
                     mode:=sim: MuJoCo en lugar del brazo (mismo flujo de topicos)
  ik_nero            config/ik_nero.yaml + modelo solo-brazo (scene_nero_arm.xml)
  waypoint_manager   /commands/waypoints -> /ik/desired_pose (y pinza)
  proximity_sensor   Arduino UNO R4 por USB -> /proximity (sensor:=false para no lanzarlo)
  espejo_mujoco      (solo mode:=real) MuJoCo que copia el brazo real y ubica el cubo con el
                     sensor (espejo:=false para no abrirlo)

Las rutinas van ENCIMA de esta base y no la relanzan:
  ros2 launch grupo2_pkg nero_base.launch.py                     # T1
  ros2 launch grupo2_pkg recoger_cubo_real.launch.py             # T2
  ros2 launch grupo2_pkg armar_piramide_real.launch.py           # T2
  bash ./test_waypoint_real.sh                                   # T2, prueba de un waypoint

OJO (mode:=real): al arrancar, can_module lleva el brazo a la pose inicial
[0, -0.40, 0, 2.0, 0, 0, 0]. Tener la parada de emergencia a mano.
Parada por software: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'

Ejemplos:
  ros2 launch grupo2_pkg nero_base.launch.py
  ros2 launch grupo2_pkg nero_base.launch.py sensor_port:=/dev/ttyUSB1
  ros2 launch grupo2_pkg nero_base.launch.py max_step_joint:=0.02     # sobrescribe ik_nero.yaml
  ros2 launch grupo2_pkg nero_base.launch.py mode:=sim                # sin brazo: MuJoCo + sensor real
  ros2 launch grupo2_pkg nero_base.launch.py mode:=sim sensor:=false scene:=scene_nero_cubo_real.xml
                                                                      # sim del montaje real (cubo por /control/cubo)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodos(context, *args, **kwargs):
    def arg(nombre):
        return LaunchConfiguration(nombre).perform(context)

    modo = arg('mode')
    sensor = arg('sensor') == 'true'

    # En sim el puente responde a move_j como el brazo real (ver MujocoBridge) y, si el
    # sensor real esta conectado, su sensor simulado pasa a /proximity_sim.
    # El sensor simulado a 40 Hz, como el Arduino.
    bridge_args = '-p servo_scale:=400.0 -p move_j_tau:=0.0 -p proximity.rate:=40.0'
    if sensor:
        bridge_args += ' -p proximity.topic:=proximity_sim'

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nero_ctrl'), 'launch', 'nero_can_ctrl.launch.py')),
        launch_arguments={
            'mode': modo,
            'can_port': arg('can_port'),
            'scene': arg('scene'),
            'rviz': arg('rviz'),
            'bridge_args': bridge_args,
        }.items(),
    )

    ik_override = {}
    for nombre in ('alpha', 'max_step_joint'):
        if arg(nombre):
            ik_override[nombre] = float(arg(nombre))
    ik = Node(package='grupo2_pkg', executable='ik_nero', output='screen',
              parameters=[os.path.join(get_package_share_directory('grupo2_pkg'), 'config',
                                       'ik_nero.yaml'), ik_override])

    acciones = [
        LogInfo(msg=f'[nero_base] mode={modo} can_port={arg("can_port")} sensor={sensor}'),
        driver,
        ik,
        Node(package='grupo2_pkg', executable='waypoint_manager', output='screen'),
    ]
    if modo == 'real' and arg('espejo') == 'true':
        # Solo mira: /feedback/joint_states y /proximity. Geometria y calibracion de recoger_cubo.
        acciones.append(Node(package='grupo2_pkg', executable='espejo_mujoco', output='screen',
                             parameters=[os.path.join(get_package_share_directory('grupo2_pkg'),
                                                      'config', 'recoger_cubo_real.yaml')]))
    if sensor:
        acciones.append(Node(package='grupo2_pkg', executable='proximity_sensor_node',
                             output='screen', parameters=[{'port': arg('sensor_port'),
                                                           'mediana': int(arg('mediana'))}]))
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='real', choices=['real', 'sim'],
                              description='real: brazo por CAN | sim: MuJoCo en lugar del brazo'),
        DeclareLaunchArgument('can_port', default_value='can0',
                              description='Interfaz CAN del brazo (solo mode:=real)'),
        DeclareLaunchArgument('sensor', default_value='true', choices=['true', 'false'],
                              description='Lanzar proximity_sensor_node (Arduino por USB)'),
        DeclareLaunchArgument('sensor_port', default_value='auto',
                              description='Puerto serie del sensor (auto: el primer ttyUSB*/ttyACM* que mande lecturas)'),
        DeclareLaunchArgument('mediana', default_value='3',
                              description='Filtro de mediana del sensor: lecturas por ventana (impar, 1 = sin filtro)'),
        DeclareLaunchArgument('alpha', default_value='',
                              description='ik_nero: sobrescribe alpha de ik_nero.yaml (vacio = yaml)'),
        DeclareLaunchArgument('max_step_joint', default_value='',
                              description='ik_nero: sobrescribe max_step_joint (vacio = yaml)'),
        DeclareLaunchArgument('scene', default_value='scene_nero_arm.xml',
                              description='Escena MuJoCo (solo mode:=sim). scene_nero_cubo_real.xml: '
                                          'cinta, cubo y sensor del montaje real'),
        DeclareLaunchArgument('espejo', default_value='true', choices=['true', 'false'],
                              description='mode:=real: MuJoCo espejo del brazo real y del cubo (segun el sensor)'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='RViz2 (solo mode:=sim)'),
        OpaqueFunction(function=nodos),
    ])
