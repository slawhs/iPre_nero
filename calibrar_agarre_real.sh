#!/usr/bin/env bash
# Calibracion del punto de agarre de recoger_cubo en el brazo REAL. NO lanza el driver.
#
# Lleva la pinza al punto de agarre de config/recoger_cubo_real.yaml, abierta. Pones el
# cubo a mano entre los dedos y pulsas Enter en esta terminal: la pinza sube 10 cm (abajo
# los dedos tambien dan eco) y mide la distancia del sensor al cubo. La guarda en
# ~/.ros/grupo2/calibracion_agarre.yaml; recoger_cubo_real la usa.
#
# Flujo completo (mismo ROS_DOMAIN_ID, brazo en pose inicial):
#   T1: ros2 launch grupo2_pkg nero_base.launch.py
#   T2: bash ./calibrar_agarre_real.sh               # Ctrl-C al terminar
#   T1: Ctrl-C y relanzar nero_base (el brazo vuelve a la pose inicial; quita el cubo)
#   T2: ros2 launch grupo2_pkg recoger_cubo_real.launch.py
#
# Uso:  bash ./calibrar_agarre_real.sh [archivo_de_parametros.yaml]
# Parada: ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'
set -u
PARAMS="${1:-$(ros2 pkg prefix grupo2_pkg 2>/dev/null)/share/grupo2_pkg/config/recoger_cubo_real.yaml}"
if [ ! -f "$PARAMS" ]; then
    echo "No encuentro $PARAMS. Sourcea install/setup.bash (o pasa el yaml como argumento)."
    exit 1
fi
if ! ros2 topic info /commands/waypoints -v 2>/dev/null | grep -q "Node name: waypoint_manager"; then
    echo "waypoint_manager no esta suscrito a /commands/waypoints: lanza antes nero_base.launch.py"
    echo "(mismo ROS_DOMAIN_ID: aqui es ${ROS_DOMAIN_ID:-0})."
    exit 1
fi
echo "OJO: el brazo va a moverse al punto de agarre. Parada de emergencia a mano."
exec ros2 run grupo2_pkg calibrar_agarre --ros-args --params-file "$PARAMS"
