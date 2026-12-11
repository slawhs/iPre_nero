"""Teleoperación del Nero en MuJoCo con el Meta Quest (sin brazo real ni CAN).

Combina QuestArmTeleop con la simulación de iPre_nero:

  Quest --adb--> pub_pose.py --/right_handle_pose--> pub_delta_pose.py
        --/delta_pose--> mujoco_ik_pose_node.py --/control/joint_states--> mujoco_viewer.py (MuJoCo)
                                  ^                                              |
                                  +----------- /feedback/joint_states -----------+
        pub_delta_pose.py <------------------- /feedback/tcp_pose -------------+
        pub_delta_pose.py --gatillo--> /control/joint_states (gripper)

- El simulador es el puente del profesor (agx_arm_description/bringup_nero.launch.py).
  Habla los mismos tópicos que agx_arm_ctrl, así que los nodos del Quest no cambian.
- arm_ik_pose_node.py (Pinocchio + CasADi + conda) se reemplaza por
  mujoco_ik_pose_node.py, con la misma interfaz y sin dependencias nuevas.
- NERO_FLANGE_OFFSET hace que /feedback/tcp_pose sea el TCP (centro del gripper),
  el mismo punto que controla la IK (tool_translation_xyz).

Uso:
  ros2 launch oculus_reader teleop_single_nero_sim.launch.py
  ros2 launch oculus_reader teleop_single_nero_sim.launch.py scene:=scene.xml rviz:=false
  ros2 launch oculus_reader teleop_single_nero_sim.launch.py filter_type:=lowpass lowpass_hz:=1.5
  ros2 launch oculus_reader teleop_single_nero_sim.launch.py model_dir:=/ruta/agilex_arm/agilex_nero

Control derecho: B una vez (fija la referencia), luego mantener A para teleoperar,
B para detener, gatillo para el gripper.
"""

import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODEL_SUBDIR = os.path.join("mujoco", "agilex_arm", "agilex_nero")
# link7 -> TCP del gripper (igual que tcp_offset del launch real y que pinch_site)
TOOL_XYZ = [0.1755, 0.0, -0.0235]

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


def _find_model_dir(model_dir_arg):
    """Misma búsqueda que display_mujoco.launch.py, para que IK y simulador usen el mismo XML."""
    dirs = []
    if model_dir_arg:
        dirs.append(os.path.expanduser(model_dir_arg))
    if os.environ.get("NERO_MUJOCO_DIR"):
        dirs.append(os.path.expanduser(os.environ["NERO_MUJOCO_DIR"]))
    try:
        dirs.append(os.path.join(get_package_share_directory("agx_arm_description"), MODEL_SUBDIR))
    except PackageNotFoundError:
        pass
    d = Path(__file__).resolve().parent
    while True:
        dirs.append(str(d / MODEL_SUBDIR))
        dirs.append(str(d / "src" / MODEL_SUBDIR))
        if d.parent == d:
            break
        d = d.parent
    return dirs


def launch_setup(context, *args, **kwargs):
    scene = LaunchConfiguration("scene").perform(context)
    candidates = _find_model_dir(LaunchConfiguration("model_dir").perform(context))
    model_dir = next((c for c in candidates if os.path.isfile(os.path.join(c, scene))), None)
    if model_dir is None:
        raise FileNotFoundError(
            f"No se encontró la escena '{scene}'. Carpetas probadas:\n  "
            + "\n  ".join(candidates)
            + "\nUsa model_dir:=<carpeta agilex_arm/agilex_nero> o define NERO_MUJOCO_DIR."
        )
    scene_path = os.path.join(model_dir, scene)
    oculus_share = get_package_share_directory("oculus_reader")
    desc_share = get_package_share_directory("agx_arm_description")

    # 1) MuJoCo + puente ROS (+ RViz con el modelo del brazo)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, "launch", "bringup_nero.launch.py")),
        launch_arguments={"scene": scene, "rviz": LaunchConfiguration("rviz")}.items(),
    )

    # 2) IK con MuJoCo: /delta_pose -> /control/joint_states
    ik = Node(
        package="oculus_reader",
        executable="mujoco_ik_pose_node.py",
        name="arm_ik_pose_node",
        output="screen",
        parameters=[{
            "model_path": scene_path,
            "tool_translation_xyz": TOOL_XYZ,
            # un array vacío no tiene tipo en ROS 2: se manda [0.0] (ignorado por tamaño)
            "zone_spheres": ZONE_SPHERES or [0.0],
            "zone_boxes": ZONE_BOXES or [0.0],
            "cbf_margin": CBF_MARGIN,
            "filter_type": LaunchConfiguration("filter_type").perform(context),
            "lowpass_hz": float(LaunchConfiguration("lowpass_hz").perform(context)),
        }],
    )

    # 3) Poses del control del Quest -> /right_handle_pose (+ TF)
    pub_pose = Node(
        package="oculus_reader",
        executable="pub_pose.py",
        name="pub_pose_node",
        output="screen",
        arguments=["--ros-args", "-p", "ros_to_arm_rpy:=[-1.5708, 0.0, 0.0]"],
    )

    # 4) Botones A/B + delta de pose + gatillo -> gripper.
    #    Se retrasa para que tome como referencia el TCP ya en la pose inicial.
    pub_delta = Node(
        package="oculus_reader",
        executable="pub_delta_pose.py",
        name="pub_delta_pose_node",
        output="screen",
    )

    # 5) RViz con los marcos del control/visor (para alinear ros_to_arm_rpy)
    rviz_quest = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_quest",
        output="screen",
        arguments=["-d", os.path.join(oculus_share, "config", "oculus_reader.rviz")],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    delay = float(LaunchConfiguration("start_delay").perform(context))
    return [
        LogInfo(msg=f"[teleop_sim] escena: {scene_path}"),
        # display_mujoco.launch.py busca la escena primero en NERO_MUJOCO_DIR
        SetEnvironmentVariable("NERO_MUJOCO_DIR", model_dir),
        # feedback/tcp_pose = TCP (link7 + offset), formato X Y Z QX QY QZ QW
        SetEnvironmentVariable("NERO_FLANGE_OFFSET", " ".join(map(str, TOOL_XYZ + [0.0, 0.0, 0.0, 1.0]))),
        sim,
        ik,
        pub_pose,
        rviz_quest,
        TimerAction(period=delay, actions=[pub_delta]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "scene", default_value="scene_nero_arm.xml",
            choices=["scene.xml", "scene_nero_arm.xml", "scene_nero_cubo.xml", "nero.xml", "nero_arm.xml"],
            description="Escena MuJoCo dentro de mujoco/agilex_arm/agilex_nero/"),
        DeclareLaunchArgument(
            "model_dir", default_value="",
            description="Carpeta agilex_arm/agilex_nero (opcional)"),
        DeclareLaunchArgument(
            "rviz", default_value="true", choices=["true", "false"],
            description="Lanzar RViz (brazo + marcos del Quest)"),
        DeclareLaunchArgument(
            "start_delay", default_value="8.0",
            description="Segundos antes de lanzar pub_delta_pose (el brazo va a la pose inicial)"),
        DeclareLaunchArgument("filter_type", default_value="one_euro", choices=["one_euro", "lowpass"],
                              description="Filtro de la pose: one_euro (adaptativo) o lowpass (fijo, suaviza siempre)"),
        DeclareLaunchArgument("lowpass_hz", default_value="1.5",
                              description="Corte del pasa-bajos [Hz] (filter_type:=lowpass)"),
        OpaqueFunction(function=launch_setup),
    ])
