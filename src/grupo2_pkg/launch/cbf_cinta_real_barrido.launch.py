"""Versión 2 en el brazo real: la pinza barre la cinta a velocidad constante y esquiva los cubos.

Es cbf_cinta_real.launch.py (mismos argumentos y comprobaciones previas) con
barrer_cinta en lugar de esquivar_cubos_cinta. barrer_cinta publica
/cbf/y_brazo, y con eso estimador_cubos_sensor sigue la pinza en movimiento.

  ros2 launch grupo2_pkg cbf_cinta_real_barrido.launch.py obstaculos:=sensor sensor_port:=/dev/ttyUSB0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

Q_TRANSITO = [0.0, 0.261, 0.0, 1.582, 0.0, 0.0, 1.299]   # igual que cbf_cinta_real.launch.py


def generate_launch_description():
    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('grupo2_pkg'), 'launch', 'cbf_cinta_real.launch.py')),
        launch_arguments={'demo': 'false'}.items())
    f = lambda k: ParameterValue(LaunchConfiguration(k), value_type=float)
    barrido = Node(
        package='grupo2_pkg', executable='barrer_cinta', output='screen',
        parameters=[{'q_inicial': Q_TRANSITO, 'transito': True, 'z': f('z_espera'),
                     'y_min': f('y_min'), 'y_max': f('y_max'), 'v_barrido': f('v_barrido')}])
    return LaunchDescription([
        DeclareLaunchArgument('y_min', default_value='-0.15', description='Extremo del barrido [m]'),
        DeclareLaunchArgument('y_max', default_value='0.15', description='Extremo del barrido [m]'),
        DeclareLaunchArgument('v_barrido', default_value='0.03', description='Velocidad del barrido [m/s]'),
        DeclareLaunchArgument('z_espera', default_value='0.13'),
        DeclareLaunchArgument('start_delay', default_value='8.0'),
        base,
        TimerAction(period=LaunchConfiguration('start_delay'), actions=[barrido]),
    ])
