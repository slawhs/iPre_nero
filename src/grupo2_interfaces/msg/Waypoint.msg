# Un comando para el ejecutor de waypoints (grupo2_pkg/waypoint_manager.py).
#
# Cada mensaje es UN comando: o mueve el brazo, o mueve el gripper, nunca los
# dos. Van separados a propósito: el ejecutor solo acciona el gripper después de
# confirmar la llegada, así que un comando mixto con una pose inalcanzable se
# comería el timeout sin llegar a tocar la pinza.

# Comandos admitidos (string para que se lea directo en `ros2 topic echo`)
string COMMAND_MOVE=move
string COMMAND_GRIPPER=gripper

# Identificador asignado por quien publica, para poder cancelarlo por id.
# 0 = sin identificador (se ejecuta igual, pero no se puede cancelar por id).
uint16 id

# COMMAND_MOVE o COMMAND_GRIPPER
string command

# Posición del pinch_site (centro de los dedos de la pinza, site del modelo MuJoCo) en metros,
# en el marco base_link. Solo se usa si command == COMMAND_MOVE. La resuelve ik_nero.
# Ojo: ya no es la pose de link7 que reporta /feedback/tcp_pose (el pinch_site está ~13.5 cm adelante).
geometry_msgs/Point position

# Orientación del pinch_site en GRADOS, en el marco base_link: roll gira sobre X, pitch sobre Y
# y yaw sobre Z (ejes fijos, convención de ROS). waypoint_manager los pasa a radianes y a cuaternión.
# Solo se usan si command == COMMAND_MOVE.
float64 roll
float64 pitch
float64 yaw

# Apertura total del gripper en metros. Solo se usa si command == COMMAND_GRIPPER.
float64 gripper_width
