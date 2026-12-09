"""Simulacion exclusiva de la piramide (nunca inicia el backend CAN real)."""
from pathlib import Path
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, TimerAction, EmitEvent, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessIO, OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def workspace():
    for p in Path(__file__).resolve().parents:
        if (p / 'src/agx_arm_description/scripts/mujoco_piramide_cinta.py').is_file():
            return p
    raise FileNotFoundError('No se encontro el workspace fuente de la piramide.')


def generate_launch_description():
    root = workspace()
    model = Path(os.environ.get('NERO_MUJOCO_DIR',
                 str(root / 'src/mujoco/agilex_arm/agilex_nero')))
    scene = model / 'scene_nero_piramide_cinta.xml'
    script = root / 'src/agx_arm_description/scripts/mujoco_piramide_cinta.py'
    if not scene.is_file():
        raise FileNotFoundError(str(scene))
    viewer = ExecuteProcess(cmd=['python3', str(script), str(scene), '--cube-speed', LaunchConfiguration('cube_speed')], output='screen')
    main = Node(package='nero_ctrl', executable='main_node', name='main_node', output='screen')
    can = Node(package='nero_ctrl', executable='can_module', name='can_module', output='screen')
    ik = Node(package='grupo2_pkg', executable='ik_nero', output='screen',
              # Mismos parametros que en el brazo real (config/ik_nero.yaml) y modelo solo-brazo.
              parameters=[os.path.join(get_package_share_directory('grupo2_pkg'), 'config', 'ik_nero.yaml'),
                          {'robot_path': str(model / 'scene_nero_arm.xml')}])
    manager = Node(package='grupo2_pkg', executable='waypoint_manager', output='screen')
    start = ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '-w', '1',
                                '/start_running_nodes', 'std_msgs/msg/Bool', '{data: true}'],
                           output='screen')
    started = False

    def after_home(event):
        nonlocal started
        if not started and 'Published initial joint states (attempt 3/3)' in event.text.decode(errors='ignore'):
            started = True
            return [ik, manager]
        return None

    return LaunchDescription([
        DeclareLaunchArgument('cube_speed', default_value='0.04'),
        RegisterEventHandler(OnProcessIO(target_action=can, on_stdout=after_home, on_stderr=after_home)),
        RegisterEventHandler(OnProcessExit(target_action=viewer,
            on_exit=[EmitEvent(event=Shutdown(reason='Visor de piramide cerrado'))])),
        viewer,
        TimerAction(period=2.0, actions=[main, can, start]),
    ])
