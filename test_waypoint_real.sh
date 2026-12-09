#!/usr/bin/env bash
# Prueba de un waypoint en el brazo REAL, grabando un rosbag. NO lanza el driver.
#
# Antes, en otras terminales (mismo ROS_DOMAIN_ID):
#   T1: ros2 launch nero_ctrl nero_can_ctrl.launch.py mode:=real    (brazo en pose inicial)
#   T2: ik_nero + waypoint_manager (ver el comando en la salida de este script)
#
# Uso:  source ./entorno_piramide.sh && bash ./test_waypoint_real.sh [dz_m]
# Mueve el pinch_site dz (por defecto 0.03 m) hacia ARRIBA desde la pose inicial
# [0, -0.40, 0, 2.0, 0, 0, 0] y lo devuelve. Pose de la pinza en la pose inicial
# (FK del modelo): (-0.2841, 0.0, 0.4117), q = (0.010325, 0.707031, -0.707031, 0.010325).
# Validado en simulacion con config/ik_nero.yaml: ~0.7 s por tramo, error < 4 mm.
# Parada: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'
set -u
DZ="${1:-0.03}"
Z0=0.4117
Z1=$(python3 -c "print(round($Z0 + $DZ, 4))")
Q='orientation: {x: 0.010325, y: 0.707031, z: -0.707031, w: 0.010325}'
BAG=~/nero_bags/waypoint_test_$(date +%Y%m%d_%H%M%S)
mkdir -p ~/nero_bags

if ! ros2 topic list 2>/dev/null | grep -qx /ik/state; then
    echo "No veo /ik/state en ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}. Lanza antes, en T2:"
    echo "  ros2 run grupo2_pkg ik_nero --ros-args --params-file install/grupo2_pkg/share/grupo2_pkg/config/ik_nero.yaml -p robot_path:=\$NERO_MUJOCO_DIR/scene_nero_arm.xml &"
    echo "  ros2 run grupo2_pkg waypoint_manager"
    exit 1
fi

echo "Grabando en $BAG"
ros2 bag record -o "$BAG" /control/move_j /control/joint_states /feedback/joint_states \
    /feedback/arm_status /feedback/tcp_pose /ik/state /ik/desired_pose \
    /commands/waypoints /commands/estop /rosout >/dev/null 2>&1 &
REC=$!
trap 'kill -INT $REC 2>/dev/null; wait $REC 2>/dev/null; echo "Bag: $BAG"' EXIT
sleep 3   # que el grabador se suscriba y registre unos segundos de reposo

read -r -p "Subir la pinza $DZ m (z $Z0 -> $Z1)? [Enter = si, Ctrl-C = no] " _
ros2 topic pub --once -w 1 /commands/waypoints grupo2_interfaces/msg/Waypoint \
    "{id: 901, command: move, pose: {position: {x: -0.2841, y: 0.0, z: $Z1}, $Q}}" >/dev/null
echo "Enviado id=901 (arriba). Mira el log de waypoint_manager: 'Completado id=901'."
sleep 10

read -r -p "Volver a la pose inicial (z $Z0)? [Enter = si, Ctrl-C = no] " _
ros2 topic pub --once -w 1 /commands/waypoints grupo2_interfaces/msg/Waypoint \
    "{id: 902, command: move, pose: {position: {x: -0.2841, y: 0.0, z: $Z0}, $Q}}" >/dev/null
echo "Enviado id=902 (vuelta)."
sleep 10
