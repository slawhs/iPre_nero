"""Simulacion de la CBF sobre la cinta (nunca inicia el backend CAN real).

  mujoco_cbf_cinta.py  -> cinta con un cubo cada `periodo` s, publica /cbf/obstaculos
  ik_nero_cbf          -> ik_nero + filtro CBF: pasa por arriba de los cubos
  esquivar_cubos_cinta -> mantiene la pinza baja sobre la cinta (si demo:=true)

Uso:
  ros2 launch grupo2_pkg simulacion_cbf_cinta.launch.py
  ros2 launch grupo2_pkg simulacion_cbf_cinta.launch.py cube_speed:=0.08 periodo:=4.0 cbf:=false
"""
from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Colina de la CBF: la misma en el IK y en el dibujo del visor.
CBF_ALTURA = 0.075
CBF_SIGMA = 0.06


def workspace():
    for p in Path(__file__).resolve().parents:
        if (p / 'src/agx_arm_description/scripts/mujoco_cbf_cinta.py').is_file():
            return p
    raise FileNotFoundError('No se encontro el workspace fuente (mujoco_cbf_cinta.py).')


def generate_launch_description():
    root = workspace()
    model = Path(os.environ.get('NERO_MUJOCO_DIR', str(root / 'src/mujoco/agilex_arm/agilex_nero')))
    scene = model / 'scene_nero_piramide_cinta.xml'
    script = root / 'src/agx_arm_description/scripts/mujoco_cbf_cinta.py'
    if not scene.is_file():
        raise FileNotFoundError(str(scene))

    viewer = ExecuteProcess(
        cmd=['python3', str(script), str(scene),
             '--cube-speed', LaunchConfiguration('cube_speed'),
             '--periodo', LaunchConfiguration('periodo'),
             '--cbf-altura', str(CBF_ALTURA), '--cbf-sigma', str(CBF_SIGMA)],
        output='screen')
    main = Node(package='nero_ctrl', executable='main_node', name='main_node', output='screen')
    can = Node(package='nero_ctrl', executable='can_module', name='can_module', output='screen')
    ik = Node(package='grupo2_pkg', executable='ik_nero_cbf', name='ik_nero', output='screen',
              parameters=[{'robot_path': str(scene), 'alpha': 1.0,
                           'max_step_joint': 0.5, 'max_stall_cycles': 1000,
                           'cbf_enable': ParameterValue(LaunchConfiguration('cbf'), value_type=bool),
                           'cbf_altura': CBF_ALTURA, 'cbf_sigma': CBF_SIGMA}])
    demo = Node(package='grupo2_pkg', executable='esquivar_cubos_cinta', output='screen',
                condition=IfCondition(LaunchConfiguration('demo')))
    start = ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                                '/start_running_nodes', 'std_msgs/msg/Bool', '{data: true}'],
                           output='screen')
    started = False

    def after_home(event):
        nonlocal started
        if not started and 'Published initial joint states (attempt 3/3)' in event.text.decode(errors='ignore'):
            started = True
            return [ik, TimerAction(period=2.0, actions=[demo])]
        return None

    return LaunchDescription([
        DeclareLaunchArgument('cube_speed', default_value='0.06', description='m/s de la cinta'),
        DeclareLaunchArgument('periodo', default_value='6.0', description='s entre cubos'),
        DeclareLaunchArgument('cbf', default_value='true', description='false = sin CBF (para comparar)'),
        DeclareLaunchArgument('demo', default_value='true', description='lanza esquivar_cubos_cinta'),
        RegisterEventHandler(OnProcessIO(target_action=can, on_stdout=after_home, on_stderr=after_home)),
        RegisterEventHandler(OnProcessExit(target_action=viewer,
            on_exit=[EmitEvent(event=Shutdown(reason='Visor de la cinta CBF cerrado'))])),
        viewer,
        TimerAction(period=2.0, actions=[main, can, start]),
    ])
