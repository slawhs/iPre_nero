# Estado del nodo de cinemática inversa (grupo2_pkg/ik_nero.py), publicado en /ik/state.
#
# Lo lee el ejecutor de waypoints para saber si el brazo llegó a la pose pedida
# o si el solver no logra acercarse a ella.

# Estados posibles (string para que se lea directo en `ros2 topic echo`)
# Aún no hay objetivo o todavía no llega el estado articular del brazo.
string STATE_WAITING=waiting
# Hay objetivo y el error sigue bajando.
string STATE_MOVING=moving
# Error de posición y de orientación dentro de las tolerancias.
string STATE_REACHED=reached
# Hay objetivo, no llegó y el error lleva demasiados ciclos sin mejorar.
# El nodo deja de publicar movimientos hasta que llegue un objetivo distinto.
string STATE_NOT_CONVERGED=not_converged
# Dejaron de llegar objetivos: el nodo dejó de publicar movimientos.
string STATE_TIMEOUT=waypoint_timeout

# Uno de los STATE_*
string state

# Norma del error de posición del pinch_site, en metros (NaN si aún no se calcula).
float64 error_pos

# Norma del error de orientación del pinch_site, en radianes (NaN si aún no se calcula).
float64 error_rot

# Última pose objetivo recibida (pose del pinch_site, en el marco base_link).
geometry_msgs/Pose target
