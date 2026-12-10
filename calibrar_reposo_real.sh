#!/usr/bin/env bash
# Calibracion del sensor LATERAL (modo_sensor: lateral) en el brazo REAL. NO lanza el driver.
#
# Lleva la pinza al punto de agarre de config/recoger_cubo_real.yaml, abierta (como espera
# en la rutina: la pinza puede estar en el haz). Por esta terminal:
#   1. Enter con la cinta vacia delante del sensor        -> lectura de reposo
#   2. Enter con un cubo quieto en la cinta, en el haz     -> lectura del cubo (s = saltar)
# Guarda en ~/.ros/grupo2/calibracion_sensor_lateral.yaml; la rutina con modo_sensor
# lateral cuenta "cubo" cuando la lectura baja del punto medio entre las dos.
#
# Flujo completo (mismo ROS_DOMAIN_ID, brazo en pose inicial):
#   T1: ros2 launch grupo2_pkg nero_base.launch.py
#   T2: bash ./calibrar_reposo_real.sh               # Ctrl-C al terminar
#   T1: Ctrl-C y relanzar nero_base (el brazo vuelve a la pose inicial; quita el cubo)
#   T2: ros2 launch grupo2_pkg recoger_cubo_real.launch.py modo_sensor:=lateral
#
# Uso:  bash ./calibrar_reposo_real.sh [archivo_de_parametros.yaml]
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
exec ros2 run grupo2_pkg calibrar_reposo --ros-args --params-file "$PARAMS"
