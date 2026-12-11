"""Teleoperación del Nero REAL con el Meta Quest, con la IK + CBF de MuJoCo.

Misma cadena que la simulación, cambiando solo el simulador por el driver real:

  Quest -> pub_pose -> pub_delta_pose -> /delta_pose -> mujoco_ik_pose_node (IK + CBF)
        -> /control/joint_states -> agx_arm_ctrl (CAN) -> brazo real
                                         |
  /feedback/joint_states, /feedback/tcp_pose <---------+

Reemplaza a arm_ik_pose_node.py (Pinocchio + CasADi) por mujoco_ik_pose_node.py.
El modelo MuJoCo sirve para la cinemática y, con mujoco_viewer:=true (por defecto), se
abre además una ventana de MuJoCo que refleja el brazo real (gemelo digital) y muestra
el objetivo del Quest como una esfera verde. No hay física: solo se visualiza.

ANTES: nero_can_ctrl corriendo (es el ÚNICO driver del brazo):
         ros2 launch nero_ctrl nero_can_ctrl.launch.py fast_mode:=true
       Comprobar:  ros2 topic info /feedback/joint_states   -> Publisher count: 1
       (Sin nero_can_ctrl: start_driver:=true, con el CAN activo, `ip link show can0`.)
       La IK controla la brida (link7), igual que /feedback/tcp_pose con tcp_offset 0.
PRUDENCIA: brazo despejado, mano en el botón de parada, primera prueba lenta.

  ros2 launch oculus_reader teleop_single_nero_real.launch.py
  ros2 launch oculus_reader teleop_single_nero_real.launch.py start_driver:=true   # sin nero_can_ctrl LANZAR ESTE
  ros2 launch oculus_reader teleop_single_nero_real.launch.py go_to_initial_pose:=false
  ros2 launch oculus_reader teleop_single_nero_real.launch.py mujoco_viewer:=false
  # más suave (más retardo) / más directo (más temblor):
  ros2 launch oculus_reader teleop_single_nero_real.launch.py pos_min_cutoff:=0.6
  ros2 launch oculus_reader teleop_single_nero_real.launch.py pos_min_cutoff:=2.0
  # pasa-bajos fijo (suaviza siempre, con algo de retardo) en vez del One Euro:
  ros2 launch oculus_reader teleop_single_nero_real.launch.py filter_type:=lowpass
  # zona muerta (quita el temblor con la mano quieta); más grande = más firme, menos fino:
  ros2 launch oculus_reader teleop_single_nero_real.launch.py pos_deadband:=0.005 rot_deadband_deg:=2.5
  ros2 launch oculus_reader teleop_single_nero_real.launch.py filter_type:=lowpass lowpass_hz:=1.0
  # más lento (primera prueba) / más ágil cuando ya esté probado:
  ros2 launch oculus_reader teleop_single_nero_real.launch.py max_lin_speed:=0.08 max_lin_accel:=0.3
  ros2 launch oculus_reader teleop_single_nero_real.launch.py max_lin_speed:=0.25 max_lin_accel:=1.0
"""

import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODEL_SUBDIR = os.path.join("mujoco", "agilex_arm", "agilex_nero")
SCENE = "scene_nero_arm.xml"   # solo cinemática: sin mesa ni cubo
# Punto que controla la IK, relativo a link7 (la brida). [0, 0, 0] = la brida, el mismo
# punto que publica /feedback/tcp_pose el driver de nero_can_ctrl (tcp_offset = 0), que
# pub_delta_pose usa como referencia al empezar (A). IK y driver DEBEN usar el mismo offset.
TOOL_XYZ = [0.0, 0.0, 0.0]
TCP_OFFSET = "[" + ", ".join(str(v) for v in TOOL_XYZ) + ", 0.0, 0.0, 0.0]"

# ---- Zona prohibida (CBF), marco base_link [m] ----
# Una sola caja: la MESA bajo el brazo, por delante de él (-x), para no pasarla a llevar.
# Supone que la base del brazo está apoyada en la mesa (superficie en z = MESA_Z).
# La cara superior se sube MESA_HOLGURA: los puntos que vigila la CBF (link4..7 y el
# origen de los dedos, gripper_link1/2) quedan por encima de las puntas de los dedos.
# AJUSTAR a la mesa real antes de usar en el robot.
MESA_Z = -0.04        # altura de la superficie de la mesa en base_link
MESA_HOLGURA = 0.05   # cuánto se sube la cara superior de la zona sobre la mesa
MESA_X = (-0.80, -0.10)   # desde dónde hasta dónde llega por delante (deja libre la base)
MESA_Y = (-0.60, 0.60)    # ancho de la mesa
MESA_ESPESOR = 0.20
_top = MESA_Z + MESA_HOLGURA
ZONE_SPHERES = []
ZONE_BOXES = [
    (MESA_X[0] + MESA_X[1]) / 2, (MESA_Y[0] + MESA_Y[1]) / 2, _top - MESA_ESPESOR / 2,
    (MESA_X[1] - MESA_X[0]) / 2, (MESA_Y[1] - MESA_Y[0]) / 2, MESA_ESPESOR / 2,
]
CBF_MARGIN = 0.03   # holgura alrededor de la zona [m] (≈ grosor del brazo)


def _model_dirs(arg):
    dirs = []
    if arg:
        dirs.append(os.path.expanduser(arg))
    if os.environ.get("NERO_MUJOCO_DIR"):
        dirs.append(os.path.expanduser(os.environ["NERO_MUJOCO_DIR"]))
    try:
        dirs.append(os.path.join(get_package_share_directory("agx_arm_description"), MODEL_SUBDIR))
    except PackageNotFoundError:
        pass
    d = Path(__file__).resolve().parent
    while True:
        dirs += [str(d / MODEL_SUBDIR), str(d / "src" / MODEL_SUBDIR)]
        if d.parent == d:
            break
        d = d.parent
    dirs.append(os.path.expanduser(os.path.join("~/iPre_nero/src", MODEL_SUBDIR)))
    return dirs


def launch_setup(context, *args, **kwargs):
    cands = _model_dirs(LaunchConfiguration("model_dir").perform(context))
    model_dir = next((c for c in cands if os.path.isfile(os.path.join(c, SCENE))), None)
    if model_dir is None:
        raise FileNotFoundError(
            f"No se encontró {SCENE}. Probado:\n  " + "\n  ".join(cands)
            + "\nUsa model_dir:=<carpeta agilex_arm/agilex_nero>.")
    scene_path = os.path.join(model_dir, SCENE)
    oculus_share = get_package_share_directory("oculus_reader")
    ctrl_share = get_package_share_directory("agx_arm_ctrl")

    start_driver = LaunchConfiguration("start_driver").perform(context) == "true"
    # 1) Driver real por CAN (+ RViz del brazo), SOLO con start_driver:=true. Por defecto se usa
    #    el de nero_can_ctrl: dos drivers en el mismo CAN mezclan feedback y duplican comandos.
    #    tcp_offset hace que
    #    /feedback/tcp_pose sea el centro del gripper, igual que la IK.
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ctrl_share, "launch", "start_single_agx_arm_rviz.launch.py")),
        launch_arguments={
            "can_port": LaunchConfiguration("can_port"),
            "arm_type": "nero",
            "auto_enable": "true",
            "effector_type": "agx_gripper",
            "tcp_offset": TCP_OFFSET,
            "control": "false",
            "fast_mode": LaunchConfiguration("fast_mode"),
        }.items(),
    )

    # 2) IK + CBF con MuJoCo
    ik = Node(
        package="oculus_reader",
        executable="mujoco_ik_pose_node.py",
        name="arm_ik_pose_node",
        output="screen",
        parameters=[{
            "model_path": scene_path,
            "tool_translation_xyz": TOOL_XYZ,
            "zone_spheres": ZONE_SPHERES or [0.0],
            "zone_boxes": ZONE_BOXES or [0.0],
            "cbf_margin": CBF_MARGIN,
            # el brazo real es más lento que el simulado: límite de velocidad prudente
            "max_joint_speed": float(LaunchConfiguration("max_joint_speed").perform(context)),
            "go_to_initial_pose": LaunchConfiguration("go_to_initial_pose").perform(context) == "true",
            # anti-temblor
            "control_rate_hz": float(LaunchConfiguration("control_rate_hz").perform(context)),
            "filter_type": LaunchConfiguration("filter_type").perform(context),
            "lowpass_hz": float(LaunchConfiguration("lowpass_hz").perform(context)),
            "pos_min_cutoff": float(LaunchConfiguration("pos_min_cutoff").perform(context)),
            "rot_min_cutoff": float(LaunchConfiguration("rot_min_cutoff").perform(context)),
            "output_tau": float(LaunchConfiguration("output_tau").perform(context)),
            # perfil de movimiento: velocidad y aceleración (cambios de velocidad) limitadas
            **{n: float(LaunchConfiguration(n).perform(context)) for n in (
                "max_joint_accel", "max_lin_speed", "max_lin_accel",
                "max_ang_speed", "max_ang_accel", "max_tracking_error",
                "pos_deadband", "rot_deadband_deg")},
        }],
    )

    # Ventana de MuJoCo (gemelo digital del brazo real)
    mirror = Node(
        package="oculus_reader", executable="mujoco_mirror.py", name="mujoco_mirror",
        output="screen",
        parameters=[{"model_path": scene_path,
                     "zone_spheres": ZONE_SPHERES or [0.0],
                     "zone_boxes": ZONE_BOXES or [0.0],
                     "cbf_margin": CBF_MARGIN}],
        condition=IfCondition(LaunchConfiguration("mujoco_viewer")),
    )

    pub_pose = Node(
        package="oculus_reader", executable="pub_pose.py", name="pub_pose_node",
        output="screen",
        arguments=["--ros-args", "-p", "ros_to_arm_rpy:=[-1.5708, 0.0, 0.0]"],
    )
    pub_delta = Node(
        package="oculus_reader", executable="pub_delta_pose.py", name="pub_delta_pose_node",
        output="screen",
    )
    rviz_quest = Node(
        package="rviz2", executable="rviz2", name="rviz2_quest", output="screen",
        arguments=["-d", os.path.join(oculus_share, "config", "oculus_reader.rviz")],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    delay = float(LaunchConfiguration("start_delay").perform(context))
    if not start_driver:
        info = LogInfo(msg="[teleop_real] start_driver:=false: se usa el driver de nero_can_ctrl "
                           "(debe estar corriendo; tcp_offset 0, igual que esta IK).")
    else:
        info = LogInfo(msg="[teleop_real] start_driver:=true: se lanza un driver propio. NO lo uses "
                           "con nero_can_ctrl corriendo: habría dos drivers en el mismo CAN.")
    return [
        LogInfo(msg=f"[teleop_real] modelo (solo cinemática): {scene_path}"), info,
        *([driver] if start_driver else []), ik, mirror, pub_pose, rviz_quest,
        # pub_delta_pose espera a que el brazo llegue a la pose inicial
        TimerAction(period=delay, actions=[pub_delta]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("start_driver", default_value="false", choices=["true", "false"],
                              description="Lanzar un driver agx_arm_ctrl propio. false (por defecto): "
                                          "usar el de nero_can_ctrl, que debe estar corriendo"),
        DeclareLaunchArgument("can_port", default_value="can0",
                              description="Solo con start_driver:=true"),
        DeclareLaunchArgument("fast_mode", default_value="true", choices=["true", "false"],
                              description="Solo con start_driver:=true (con nero_can_ctrl se elige allí): "
                                          "true: move_js (MIT, streaming). false: move_j"),
        DeclareLaunchArgument("max_joint_speed", default_value="0.6",
                              description="Límite de velocidad articular del comando [rad/s]"),
        DeclareLaunchArgument("go_to_initial_pose", default_value="true",
                              choices=["true", "false"],
                              description="Mover el brazo a la pose inicial de teleop al arrancar"),
        DeclareLaunchArgument("model_dir", default_value=""),
        DeclareLaunchArgument("mujoco_viewer", default_value="true", choices=["true", "false"],
                              description="Abrir la ventana de MuJoCo que refleja el brazo real"),
        DeclareLaunchArgument("max_joint_accel", default_value="2.0",
                              description="Límite de aceleración articular [rad/s^2]"),
        DeclareLaunchArgument("max_lin_speed", default_value="0.15",
                              description="Velocidad máxima del TCP [m/s]"),
        DeclareLaunchArgument("max_lin_accel", default_value="0.6",
                              description="Aceleración máxima del TCP [m/s^2]"),
        DeclareLaunchArgument("max_ang_speed", default_value="0.8",
                              description="Velocidad angular máxima del TCP [rad/s]"),
        DeclareLaunchArgument("max_ang_accel", default_value="2.0",
                              description="Aceleración angular máxima del TCP [rad/s^2]"),
        DeclareLaunchArgument("max_tracking_error", default_value="0.5",
                              description="Error comando-brazo [rad], sostenido 0.25 s, que bloquea la teleop"),
        DeclareLaunchArgument("control_rate_hz", default_value="100.0",
                              description="Frecuencia fija del lazo IK -> comando [Hz]"),
        DeclareLaunchArgument("filter_type", default_value="one_euro", choices=["one_euro", "lowpass"],
                              description="Filtro de la pose: one_euro (adaptativo) o lowpass (fijo, suaviza siempre)"),
        DeclareLaunchArgument("lowpass_hz", default_value="1.5",
                              description="Corte del pasa-bajos [Hz] (filter_type:=lowpass): menor = más suave y más retardo"),
        DeclareLaunchArgument("pos_min_cutoff", default_value="1.0",
                              description="Filtro de posición [Hz]: menor = más suave y más retardo"),
        DeclareLaunchArgument("rot_min_cutoff", default_value="1.0",
                              description="Filtro de orientación [Hz]"),
        DeclareLaunchArgument("pos_deadband", default_value="0.003",
                              description="Zona muerta de posición [m]: con la mano quieta el brazo no se mueve"),
        DeclareLaunchArgument("rot_deadband_deg", default_value="1.5",
                              description="Zona muerta de orientación [grados]"),
        DeclareLaunchArgument("output_tau", default_value="0.0",
                              description="Suavizado articular [s] (0 = desactivado)"),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("start_delay", default_value="15.0",
                              description="Segundos antes de lanzar pub_delta_pose"),
        OpaqueFunction(function=launch_setup),
    ])
