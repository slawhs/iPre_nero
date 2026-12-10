"""CBF sobre la cinta con el brazo Nero REAL.

Misma cadena que simulacion_cbf_cinta.launch.py, cambiando el simulador por el driver real:

  esquivar_cubos_cinta -> /ik/desired_pose -> ik_nero_cbf (IK + CBF + limitador)
      -> /control/joint_states -> agx_arm_ctrl (CAN, fast_mode: move_js) -> brazo real
                                         |
  /feedback/joint_states <---------------+

  /cbf/obstaculos <- cubos_virtuales               (obstaculos:=virtual)
                  <- estimador_cubos_sensor <- /proximity <- proximity_sensor_node (URM37 USB)
                                                                   (obstaculos:=sensor)

Diferencias con la simulación:
  - No hay MuJoCo simulando: el driver real publica /feedback/joint_states.
    visor:=true abre un gemelo digital (visor_cbf_real.py) que solo dibuja.
  - ik_nero_cbf publica en /control/joint_states con limitar_salida:=true:
    el driver en fast_mode no planifica, así que la velocidad y la aceleración
    las limita el nodo (max_joint_speed, max_joint_accel), con una guarda que
    lo bloquea si el brazo deja de seguir al comando.
  - El brazo no aparece sobre la cinta: esquivar_cubos_cinta lo lleva primero
    a Q_TRANSITO con UNA orden /control/move_j (planificada por el controlador,
    a speed_percent) y recién entonces empieza a mandar poses.
  - No se lanzan main_node / can_module (mandarían el brazo a home).

Etapas recomendadas (ver README_CBF_CINTA.md):
  2. ros2 launch grupo2_pkg cbf_cinta_real.launch.py                      # sin cubos, solo moverse
  3. ros2 launch grupo2_pkg cbf_cinta_real.launch.py obstaculos:=virtual  # cubos virtuales
  4. ros2 launch grupo2_pkg cbf_cinta_real.launch.py obstaculos:=sensor sensor_y:=<medido>

ANTES: can0 activo (ip link show can0), NINGÚN otro driver del brazo corriendo
(nero_can_ctrl, teleop...): ros2 topic info /feedback/joint_states -> 1 publisher.
PRUDENCIA: zona despejada, mano en la parada de emergencia física. Parada por software:
  ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'
  ros2 service call /emergency_stop std_srvs/srv/Empty
"""
from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Colina de la CBF: mismos valores que simulacion_cbf_cinta.launch.py.
CBF_ALTURA = 0.15
CBF_SIGMA = 0.07
CBF_ANTICIPACION = 0.5
# Pinch en (-0.34, 0, 0.23) con la pinza hacia abajo (Q_ARRIBA), sobre el centro de la
# cinta y a la altura de tránsito. Calculado con la IK del modelo: a >= 0.27 rad de los
# límites articulares, sigma_min 0.16. Si se mueve la cinta, recalcular.
Q_TRANSITO = [0.0, 0.261, 0.0, 1.582, 0.0, 0.0, 1.299]


def workspace():
    for p in Path(__file__).resolve().parents:
        if (p / 'src/agx_arm_description/scripts/visor_cbf_real.py').is_file():
            return p
    raise FileNotFoundError('No se encontro el workspace fuente (visor_cbf_real.py).')


def generate_launch_description():
    root = workspace()
    model = Path(os.environ.get('NERO_MUJOCO_DIR', str(root / 'src/mujoco/agilex_arm/agilex_nero')))
    scene = model / 'scene_nero_cbf_cinta.xml'
    if not scene.is_file():
        raise FileNotFoundError(str(scene))
    obstaculos = LaunchConfiguration('obstaculos')
    fast_mode = LaunchConfiguration('fast_mode')
    salida = PythonExpression(["'/control/joint_states' if '", fast_mode, "' == 'true' else '/control/move_j'"])

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('agx_arm_ctrl'), 'launch', 'start_single_agx_arm.launch.py')),
        launch_arguments={
            'can_port': LaunchConfiguration('can_port'),
            'arm_type': 'nero',
            'effector_type': 'agx_gripper',
            'tcp_offset': '[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]',
            'auto_enable': 'true',
            'fast_mode': fast_mode,
            'speed_percent': LaunchConfiguration('speed_percent'),
            'control_enabled': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('start_driver')),
    )
    ik = Node(
        package='grupo2_pkg', executable='ik_nero_cbf', name='ik_nero', output='screen',
        parameters=[{
            'robot_path': str(scene), 'alpha': 1.0, 'max_step_joint': 0.5, 'max_stall_cycles': 1000,
            'cbf_enable': ParameterValue(PythonExpression(["'", obstaculos, "' != 'ninguno'"]), value_type=bool),
            'cbf_altura': CBF_ALTURA, 'cbf_sigma': CBF_SIGMA, 'cbf_anticipacion': CBF_ANTICIPACION,
            'cbf_tau': ParameterValue(LaunchConfiguration('cbf_tau'), value_type=float),
            'salida_topic': ParameterValue(salida, value_type=str),
            'limitar_salida': True,
            'pinza_ancho': ParameterValue(LaunchConfiguration('pinza_ancho'), value_type=float),
            'tau_salida': ParameterValue(LaunchConfiguration('cbf_tau'), value_type=float),
            'max_joint_speed': ParameterValue(LaunchConfiguration('max_joint_speed'), value_type=float),
            'max_joint_accel': ParameterValue(LaunchConfiguration('max_joint_accel'), value_type=float),
            'max_tracking_error': ParameterValue(LaunchConfiguration('max_tracking_error'), value_type=float),
        }])
    demo = Node(
        package='grupo2_pkg', executable='esquivar_cubos_cinta', output='screen',
        parameters=[{'q_inicial': Q_TRANSITO, 'transito': True,
                     'z': ParameterValue(LaunchConfiguration('z_espera'), value_type=float)}],
        condition=IfCondition(LaunchConfiguration('demo')))
    virtuales = Node(
        package='grupo2_pkg', executable='cubos_virtuales', output='screen',
        parameters=[{'velocidad': ParameterValue(LaunchConfiguration('velocidad_virtual'), value_type=float),
                     'periodo': ParameterValue(LaunchConfiguration('periodo_virtual'), value_type=float),
                     'retardo': ParameterValue(LaunchConfiguration('retardo_virtual'), value_type=float)}],
        condition=IfCondition(PythonExpression(["'", obstaculos, "' == 'virtual'"])))
    sensor = Node(
        package='grupo2_pkg', executable='proximity_sensor_node', output='screen',
        parameters=[{'port': LaunchConfiguration('sensor_port'), 'baud': 115200}],
        condition=IfCondition(PythonExpression(["'", obstaculos, "' == 'sensor'"])))
    estimador = Node(
        package='grupo2_pkg', executable='estimador_cubos_sensor', output='screen',
        parameters=[{'sensor_y': ParameterValue(LaunchConfiguration('sensor_y'), value_type=float)}],
        condition=IfCondition(PythonExpression(["'", obstaculos, "' == 'sensor'"])))
    visor = ExecuteProcess(
        cmd=['python3', str(root / 'src/agx_arm_description/scripts/visor_cbf_real.py'), str(scene),
             '--cbf-altura', str(CBF_ALTURA), '--cbf-sigma', str(CBF_SIGMA)],
        output='screen', condition=IfCondition(LaunchConfiguration('visor')))

    return LaunchDescription([
        DeclareLaunchArgument('obstaculos', default_value='ninguno', choices=['ninguno', 'virtual', 'sensor'],
                              description='ninguno: sin cubos ni CBF | virtual: cubos virtuales | sensor: URM37 real'),
        DeclareLaunchArgument('start_driver', default_value='true', choices=['true', 'false'],
                              description='Lanzar agx_arm_ctrl. false: usar uno ya corriendo (en fast_mode)'),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('fast_mode', default_value='true', choices=['true', 'false'],
                              description='true: /control/joint_states -> move_js (como la teleop real). '
                                          'false: /control/move_j, que el brazo planifica en cada mensaje'),
        DeclareLaunchArgument('speed_percent', default_value='20',
                              description='Velocidad del controlador para la orden move_j inicial [%]'),
        DeclareLaunchArgument('max_joint_speed', default_value='0.3',
                              description='Limite de velocidad articular del comando [rad/s]'),
        DeclareLaunchArgument('max_joint_accel', default_value='1.0',
                              description='Limite de aceleracion articular del comando [rad/s^2]'),
        DeclareLaunchArgument('max_tracking_error', default_value='0.3',
                              description='Error comando-brazo [rad], sostenido 0.25 s, que bloquea el IK'),
        DeclareLaunchArgument('cbf_tau', default_value='0.1',
                              description='Respuesta supuesta del brazo [s]; tambien tau del limitador'),
        DeclareLaunchArgument('pinza_ancho', default_value='0.0',
                              description='Ancho de la pinza [m] al arrancar el IK: 0.0 = cerrada (como la '
                                          'modela la CBF). -1 = no tocarla'),
        DeclareLaunchArgument('z_espera', default_value='0.13',
                              description='Altura del pinch en espera [m]. Primeras pruebas: mas alto (p. ej. 0.20)'),
        DeclareLaunchArgument('velocidad_virtual', default_value='0.03',
                              description='m/s de los cubos virtuales (obstaculos:=virtual)'),
        DeclareLaunchArgument('periodo_virtual', default_value='10.0',
                              description='s entre cubos virtuales (obstaculos:=virtual)'),
        DeclareLaunchArgument('retardo_virtual', default_value='40.0',
                              description='s desde que arranca cubos_virtuales hasta el primer cubo: '
                                          'el brazo debe estar ya en la pose de espera'),
        DeclareLaunchArgument('sensor_port', default_value='/dev/ttyACM0',
                              description='Puerto del Arduino del sensor (obstaculos:=sensor)'),
        DeclareLaunchArgument('sensor_y', default_value='-0.4885',
                              description='y (base_link) del sensor real, medida en el montaje (obstaculos:=sensor)'),
        DeclareLaunchArgument('visor', default_value='true', choices=['true', 'false'],
                              description='Gemelo digital en MuJoCo (solo visualiza)'),
        DeclareLaunchArgument('demo', default_value='true', choices=['true', 'false'],
                              description='false: no lanza esquivar_cubos_cinta (lo usa cbf_cinta_real_barrido)'),
        DeclareLaunchArgument('start_delay', default_value='8.0',
                              description='s antes de lanzar IK, demo y cubos (tras el driver)'),
        LogInfo(msg='[cbf_real] BRAZO REAL: zona despejada y mano en la parada de emergencia.'),
        driver,
        visor,
        # El IK y la demo esperan al driver (habilitar el brazo tarda unos segundos).
        TimerAction(period=LaunchConfiguration('start_delay'), actions=[ik, demo, virtuales, sensor, estimador]),
    ])
