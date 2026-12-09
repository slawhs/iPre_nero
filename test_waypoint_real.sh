#!/usr/bin/env bash
# Prueba de waypoints en el brazo REAL, grabando un rosbag. NO lanza el driver.
# Solo envia objetivos dentro del espacio de trabajo: x < 0 e y < 0 (marco base_link).
#
# Antes, en otra terminal (mismo ROS_DOMAIN_ID), la base con el brazo en pose inicial:
#   T1: ros2 launch grupo2_pkg nero_base.launch.py      (driver + IK + sensor + manager)
#
# Uso:  bash ./test_waypoint_real.sh [paso_m]      (paso por defecto 0.03 m)
#
# Pinza (pinch_site) en la pose inicial [0, -0.40, 0, 2.0, 0, 0, 0] (FK del modelo):
#   (-0.2841, 0.0, 0.4117), q = (0.010325, 0.707031, -0.707031, 0.010325).
# Secuencia, misma orientacion, todo con x < 0 e y < 0:
#   A = inicial + paso hacia -y      (-0.2841, -0.03, 0.4117)
#   B = A + paso hacia -x            (-0.3141, -0.03, 0.4117)
#   A otra vez (el brazo queda en A, dentro del espacio de trabajo)
# IK verificada offline con el modelo (paso 0.03): margen a limites articulares >= 0.146 rad.
# Parada: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'
set -u
PASO="${1:-0.03}"
X0=-0.2841; Y0=0.0; Z0=0.4117
Q='orientation: {x: 0.010325, y: 0.707031, z: -0.707031, w: 0.010325}'

read -r AX AY BX BY < <(python3 -c "p=$PASO; print(round($X0,4), round($Y0-p,4), round($X0-p,4), round($Y0-p,4))")

# Guarda del espacio de trabajo: ningun objetivo con x >= 0 o y >= 0.
for punto in "A $AX $AY" "B $BX $BY"; do
    set -- $punto
    if ! python3 -c "import sys; sys.exit(0 if ($2 < 0 and $3 < 0) else 1)"; then
        echo "ABORTADO: $1 = ($2, $3) sale del espacio de trabajo (x < 0, y < 0). Usa un paso > 0."
        exit 1
    fi
    if ! python3 -c "import sys; sys.exit(0 if 0 < $PASO <= 0.05 else 1)"; then
        echo "ABORTADO: paso $PASO m fuera de (0, 0.05]."
        exit 1
    fi
done

BAG=~/nero_bags/waypoint_test_$(date +%Y%m%d_%H%M%S)
mkdir -p ~/nero_bags

if ! ros2 topic list 2>/dev/null | grep -qx /ik/state; then
    echo "No veo /ik/state en ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}. Lanza antes la base, en otra terminal:"
    echo "  ros2 launch grupo2_pkg nero_base.launch.py"
    exit 1
fi

echo "Grabando en $BAG"
ros2 bag record -o "$BAG" /control/move_j /control/joint_states /feedback/joint_states \
    /feedback/arm_status /feedback/tcp_pose /ik/state /ik/desired_pose \
    /commands/waypoints /commands/estop /rosout >/dev/null 2>&1 &
REC=$!
trap 'kill -INT $REC 2>/dev/null; wait $REC 2>/dev/null; echo "Bag: $BAG"' EXIT
sleep 3   # que el grabador se suscriba y registre unos segundos de reposo

enviar() {   # enviar <id> <x> <y> <descripcion>
    read -r -p "Enviar id=$1: $4 -> ($2, $3, $Z0)? [Enter = si, Ctrl-C = no] " _
    # -w N: esperar a TODOS los suscriptores actuales (waypoint_manager + grabador). Con -w 1
    # bastaba el grabador y el waypoint se perdia si el manager aun no emparejaba al publicador.
    if ! ros2 topic info -v /commands/waypoints | grep -q 'Node name: waypoint_manager'; then
        echo "waypoint_manager no esta suscrito a /commands/waypoints: no se envia nada."; exit 1
    fi
    N=$(ros2 topic info /commands/waypoints | awk '/Subscription count/ {print $3}')
    ros2 topic pub --once -w "$N" /commands/waypoints grupo2_interfaces/msg/Waypoint \
        "{id: $1, command: move, pose: {position: {x: $2, y: $3, z: $Z0}, $Q}}" >/dev/null
    echo "Enviado id=$1. Mira el log de la base: 'Completado id=$1'."
    sleep 10
}

enviar 901 "$AX" "$AY" "A: $PASO m hacia -y"
enviar 902 "$BX" "$BY" "B: $PASO m hacia -x"
enviar 903 "$AX" "$AY" "vuelta a A"
